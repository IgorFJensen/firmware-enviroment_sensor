/*
 * EnvSens Casa (develop/igor): IA de ambiente (camadas 2-3) e buffer offline.
 * Chamado pela task de sensores a cada burst (10 s).
 */
#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef struct {
    uint32_t ts;          /* hora Unix (0 = hora ainda desconhecida) */
    float t, rh, p, lux, db, voc;   /* p em hPa; NAN = sem dado */
} casa_sample_t;

void casa_init(void);
/* Uma media de 10 s: alimenta a IA, guarda no buffer se o MQTT estiver fora
 * e esvazia o buffer (envsens/<id>/backlog) quando ele volta. */
void casa_on_burst(const casa_sample_t *s);
