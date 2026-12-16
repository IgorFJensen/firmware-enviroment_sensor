/*
 * EnvSens Casa (develop/igor)
 *
 * 1) Buffer offline: com o MQTT fora (hub caiu), cada media de 10 s fica
 *    numa fila em RAM (ate 4 h). Quando o MQTT volta, a fila sai em lotes em
 *    envsens/<id>/backlog: {"r":[[ts,t,rh,p,lux,db,voc],...]}.
 *
 * 2) IA de ambiente, camadas 2 e 3 (docs/casa/arquitetura.md, secao 6):
 *    - Camada 2: linha de base por HORA DO DIA (24 faixas) de T, UR e VOC,
 *      com media/variancia exponenciais, salva no NVS. Desvio > 3 sigma
 *      (com a faixa ja treinada) vira "anomaly".
 *    - Camada 3: eventos pela forma da curva nos ultimos 5 min (resfriamento
 *      rapido, umidade subindo, VOC subindo) e dicas de conforto/mofo.
 *    Publica em envsens/<id>/insight:
 *      {"ts":..,"kind":"event|anomaly|tip","code":"..","conf":0.8,"msg":".."}
 */
#include "casa.h"

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "mqtt_handler.h"
#include "nvs.h"

static const char *TAG = "CASA";

/* ---------------- buffer offline ---------------- */
#define BACKLOG_MAX     1440   /* 4 h de medias de 10 s (~46 KB) */
#define BACKLOG_PER_MSG 10
#define BACKLOG_MSGS_PER_BURST 3

static casa_sample_t *s_bl = NULL;
static int s_bl_head = 0, s_bl_count = 0;

static void backlog_push(const casa_sample_t *s)
{
    if (s_bl == NULL || s->ts == 0) {
        return;   /* sem hora real a leitura nao serve para o historico */
    }
    s_bl[(s_bl_head + s_bl_count) % BACKLOG_MAX] = *s;
    if (s_bl_count < BACKLOG_MAX) {
        s_bl_count++;
    } else {
        s_bl_head = (s_bl_head + 1) % BACKLOG_MAX;   /* cheia: descarta a mais antiga */
    }
}

static int jf(char *o, size_t n, float v, const char *fmt)
{
    return isnan(v) ? snprintf(o, n, "null") : snprintf(o, n, fmt, (double)v);
}

static void backlog_drain(void)
{
    for (int m = 0; m < BACKLOG_MSGS_PER_BURST && s_bl_count > 0; m++) {
        char buf[900];
        int len = snprintf(buf, sizeof buf, "{\"r\":[");
        const int k = s_bl_count < BACKLOG_PER_MSG ? s_bl_count : BACKLOG_PER_MSG;
        for (int i = 0; i < k; i++) {
            const casa_sample_t *s = &s_bl[(s_bl_head + i) % BACKLOG_MAX];
            char a[6][16];
            jf(a[0], 16, s->t, "%.2f");
            jf(a[1], 16, s->rh, "%.1f");
            jf(a[2], 16, s->p, "%.1f");
            jf(a[3], 16, s->lux, "%.1f");
            jf(a[4], 16, s->db, "%.1f");
            jf(a[5], 16, s->voc, "%.0f");
            len += snprintf(buf + len, sizeof buf - len, "%s[%lu,%s,%s,%s,%s,%s,%s]",
                            i ? "," : "", (unsigned long)s->ts, a[0], a[1], a[2], a[3], a[4], a[5]);
        }
        len += snprintf(buf + len, sizeof buf - len, "]}");
        if (len >= (int)sizeof buf || mqtt_publish_v2("backlog", buf, (size_t)len, 1) != ESP_OK) {
            return;   /* tenta no proximo burst */
        }
        s_bl_head = (s_bl_head + k) % BACKLOG_MAX;
        s_bl_count -= k;
        ESP_LOGI(TAG, "backlog: %d leituras enviadas, %d na fila", k, s_bl_count);
    }
}

/* ---------------- IA de ambiente ---------------- */
typedef struct {
    float mt, vt, mrh, vrh, mvoc, vvoc;
    uint32_t n;
} hour_base_t;

static hour_base_t s_base[24];
static bool s_base_dirty = false;
static uint32_t s_bursts = 0;

#define HIST_N 36            /* 6 min de medias de 10 s */
static casa_sample_t s_hist[HIST_N];
static int s_hist_n = 0, s_hist_head = 0;

#define CODE_MAX 8
static struct { char code[20]; uint32_t last_ts; } s_cool[CODE_MAX];
static uint32_t s_humid_high_since = 0;

static void base_load(void)
{
    nvs_handle_t h;
    size_t sz = sizeof s_base;
    if (nvs_open("casa_ai", NVS_READONLY, &h) == ESP_OK) {
        if (nvs_get_blob(h, "base", s_base, &sz) != ESP_OK || sz != sizeof s_base) {
            memset(s_base, 0, sizeof s_base);
        }
        nvs_close(h);
    }
}

static void base_save(void)
{
    nvs_handle_t h;
    if (s_base_dirty && nvs_open("casa_ai", NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_blob(h, "base", s_base, sizeof s_base);
        nvs_commit(h);
        nvs_close(h);
        s_base_dirty = false;
    }
}

static void ewma(float *m, float *v, float x, uint32_t n)
{
    const float a = n < 30 ? 1.0f / (float)(n + 1) : 0.02f;   /* comeca como media simples */
    const float d = x - *m;
    *m += a * d;
    *v = (1.0f - a) * (*v + a * d * d);
}

/* true se o codigo nao foi publicado nos ultimos cooldown_s segundos */
static bool cooldown_ok(const char *code, uint32_t now, uint32_t cooldown_s)
{
    int free_i = -1, oldest = 0;
    for (int i = 0; i < CODE_MAX; i++) {
        if (strcmp(s_cool[i].code, code) == 0) {
            if (now - s_cool[i].last_ts < cooldown_s) {
                return false;
            }
            s_cool[i].last_ts = now;
            return true;
        }
        if (s_cool[i].code[0] == '\0' && free_i < 0) {
            free_i = i;
        }
        if (s_cool[i].last_ts < s_cool[oldest].last_ts) {
            oldest = i;
        }
    }
    const int i = free_i >= 0 ? free_i : oldest;
    strlcpy(s_cool[i].code, code, sizeof s_cool[i].code);
    s_cool[i].last_ts = now;
    return true;
}

static void insight(uint32_t ts, const char *kind, const char *code, float conf,
                    uint32_t cooldown_s, const char *msg)
{
    if (!cooldown_ok(code, ts, cooldown_s)) {
        return;
    }
    char buf[400];
    const int len = snprintf(buf, sizeof buf,
        "{\"ts\":%lu,\"kind\":\"%s\",\"code\":\"%s\",\"conf\":%.2f,\"msg\":\"%s\"}",
        (unsigned long)ts, kind, code, (double)conf, msg);
    ESP_LOGI(TAG, "insight %s: %s", code, msg);
    if (len > 0 && len < (int)sizeof buf) {
        mqtt_publish_v2("insight", buf, (size_t)len, 1);
    }
}

/* media de um trecho do historico curto: idx 0 = mais antigo */
static float hist_mean(int from, int to, int field)
{
    float sum = 0;
    int n = 0;
    for (int i = from; i < to && i < s_hist_n; i++) {
        const casa_sample_t *s = &s_hist[(s_hist_head + i) % HIST_N];
        const float v = field == 0 ? s->t : field == 1 ? s->rh : s->voc;
        if (!isnan(v)) {
            sum += v;
            n++;
        }
    }
    return n ? sum / n : NAN;
}

static void ai_step(const casa_sample_t *s)
{
    /* historico curto (6 min) */
    if (s_hist_n < HIST_N) {
        s_hist[(s_hist_head + s_hist_n) % HIST_N] = *s;
        s_hist_n++;
    } else {
        s_hist[s_hist_head] = *s;
        s_hist_head = (s_hist_head + 1) % HIST_N;
    }

    if (s->ts == 0) {
        return;   /* camadas 2-3 precisam da hora real (vem do hub) */
    }
    char msg[200];
    const uint32_t now = s->ts;

    /* ---- Camada 3: eventos (ultimo 1 min vs 5-6 min atras) ---- */
    if (s_hist_n == HIST_N) {
        const float t_old = hist_mean(0, 6, 0), t_new = hist_mean(HIST_N - 6, HIST_N, 0);
        const float h_old = hist_mean(0, 6, 1), h_new = hist_mean(HIST_N - 6, HIST_N, 1);
        const float v_old = hist_mean(0, 6, 2), v_new = hist_mean(HIST_N - 6, HIST_N, 2);
        const float dt = t_new - t_old, dh = h_new - h_old, dv = v_new - v_old;

        if (!isnan(dt) && dt <= -1.0f) {
            snprintf(msg, sizeof msg, "Temperatura caiu %.1f C em 5 min: ar-condicionado ligado ou janela aberta?",
                     (double)-dt);
            insight(now, "event", "cooling", fminf(1.0f, -dt / 2.0f), 900, msg);
        } else if (!isnan(dt) && dt >= 1.0f) {
            snprintf(msg, sizeof msg, "Temperatura subiu %.1f C em 5 min.", (double)dt);
            insight(now, "event", "warming", fminf(1.0f, dt / 2.0f), 900, msg);
        }
        if (!isnan(dh) && dh >= 8.0f) {
            snprintf(msg, sizeof msg, "Umidade subiu %.0f%% em 5 min: banho ou cozinha? Ventile o ambiente.",
                     (double)dh);
            insight(now, "event", "humidity_spike", fminf(1.0f, dh / 15.0f), 900, msg);
        }
        if (!isnan(dv) && (dv >= 80.0f || v_new >= 250.0f)) {
            snprintf(msg, sizeof msg, "VOC subiu para %.0f: cozinha, produtos de limpeza ou ar parado. Abra uma janela.",
                     (double)v_new);
            insight(now, "event", "voc_rise", fminf(1.0f, v_new / 400.0f), 1800, msg);
        }
    }

    /* ---- Camada 1 em forma de dica (conforto e mofo) ---- */
    if (!isnan(s->rh) && s->rh >= 70.0f) {
        if (s_humid_high_since == 0) {
            s_humid_high_since = now;
        } else if (now - s_humid_high_since >= 6 * 3600) {
            insight(now, "tip", "mold_risk", 0.8f, 6 * 3600,
                    "Umidade acima de 70% ha mais de 6 h: risco de mofo. Ventile ou use o modo seco do ar.");
        }
    } else {
        s_humid_high_since = 0;
    }
    if (!isnan(s->t) && !isnan(s->rh) && s->t >= 28.0f) {
        snprintf(msg, sizeof msg, "Calor: %.1f C com %.0f%% de umidade. Ventile ou ligue o ar.",
                 (double)s->t, (double)s->rh);
        insight(now, "tip", "hot", 0.7f, 3 * 3600, msg);
    }

    /* ---- Camada 2: linha de base por hora do dia ---- */
    time_t tt = (time_t)now;
    struct tm tm;
    localtime_r(&tt, &tm);
    hour_base_t *b = &s_base[tm.tm_hour];
    if (b->n >= 360) {   /* faixa ja viu ~1 h de dados */
        const float zt = isnan(s->t) ? 0 : (s->t - b->mt) / sqrtf(b->vt + 0.04f);
        const float zh = isnan(s->rh) ? 0 : (s->rh - b->mrh) / sqrtf(b->vrh + 1.0f);
        const float zv = isnan(s->voc) ? 0 : (s->voc - b->mvoc) / sqrtf(b->vvoc + 25.0f);
        if (fabsf(zt) > 3.0f) {
            snprintf(msg, sizeof msg, "Temperatura %.1f C fora do normal para as %02dh (normal %.1f C).",
                     (double)s->t, tm.tm_hour, (double)b->mt);
            insight(now, "anomaly", "temp_unusual", fminf(1.0f, fabsf(zt) / 6.0f), 3600, msg);
        }
        if (fabsf(zh) > 3.0f) {
            snprintf(msg, sizeof msg, "Umidade %.0f%% fora do normal para as %02dh (normal %.0f%%).",
                     (double)s->rh, tm.tm_hour, (double)b->mrh);
            insight(now, "anomaly", "rh_unusual", fminf(1.0f, fabsf(zh) / 6.0f), 3600, msg);
        }
        if (zv > 3.0f) {
            snprintf(msg, sizeof msg, "VOC %.0f acima do normal para as %02dh (normal %.0f).",
                     (double)s->voc, tm.tm_hour, (double)b->mvoc);
            insight(now, "anomaly", "voc_unusual", fminf(1.0f, zv / 6.0f), 3600, msg);
        }
    }
    if (!isnan(s->t) && !isnan(s->rh)) {
        ewma(&b->mt, &b->vt, s->t, b->n);
        ewma(&b->mrh, &b->vrh, s->rh, b->n);
        if (!isnan(s->voc)) {
            ewma(&b->mvoc, &b->vvoc, s->voc, b->n);
        }
        b->n++;
        s_base_dirty = true;
    }
}

void casa_init(void)
{
    s_bl = calloc(BACKLOG_MAX, sizeof(casa_sample_t));
    if (s_bl == NULL) {
        ESP_LOGW(TAG, "Sem memoria para o buffer offline");
    }
    base_load();
    ESP_LOGI(TAG, "IA de ambiente (camadas 2-3) e buffer offline (%d leituras) prontos", BACKLOG_MAX);
}

void casa_on_burst(const casa_sample_t *s)
{
    ai_step(s);
    if (mqtt_is_connected()) {
        backlog_drain();
    } else {
        backlog_push(s);
    }
    if (++s_bursts % 180 == 0) {   /* a cada 30 min */
        base_save();
    }
}
