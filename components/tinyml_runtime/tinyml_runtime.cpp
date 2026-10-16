#include "tinyml_runtime.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include "model_data.h"
#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
#include "tensorflow/lite/schema/schema_generated.h"


namespace {

constexpr int kSampleRate = 16000;
constexpr int kAudioSamples = 16000;
constexpr int kFrameLength = 480;
constexpr int kFrameStep = 320;
constexpr int kFftLength = 512;
constexpr int kSpectrumBins = (kFftLength / 2) + 1;
constexpr int kFrames = 49;
constexpr int kMelBins = 32;
constexpr float kLowerHz = 80.0f;
constexpr float kUpperHz = 7600.0f;
constexpr float kLogFloor = 1.0e-6f;

constexpr size_t kTensorArenaBytes = 64U * 1024U;

/* Ponto operacional escolhido para o firmware, preservando especificidade. */
constexpr float kRiskOnThreshold = TINYML_RISK_ON_THRESHOLD;
constexpr float kRiskOffThreshold = TINYML_RISK_OFF_THRESHOLD;
constexpr uint8_t kHistorySize = TINYML_HISTORY_SIZE;
constexpr uint8_t kRiskOnVotes = TINYML_RISK_ON_VOTES;
constexpr uint8_t kRiskKeepVotes = TINYML_RISK_KEEP_VOTES;

const char *TAG = "TINYML";
#if defined(TINYML_MODEL_NAME)
constexpr const char *kModelName = TINYML_MODEL_NAME;
#elif TINYML_FEATURE_MEAN_NORM
constexpr const char *kModelName = "V7";
#else
constexpr const char *kModelName = "V6.1";
#endif

alignas(16) uint8_t s_tensor_arena[kTensorArenaBytes];
/*
 * Log-mel em ponto fixo (o ESP32-C6 nao tem FPU; o FFT em float emulado
 * levava ~750 ms por janela). Janela de Hann em Q15, twiddles em Q30 e FFT
 * em int32: a amostra entra em Q4 (1/16 de LSB, |x| < 2^19) e cresce no
 * maximo 2^9 nos 9 estagios, sem estourar 32 bits. Validado contra o log-mel
 * em float do treino: erro max 0,033 em audio real (passo da entrada int8 da
 * rede ~0,11). Simulacao bit-exata em ml/fx_logmel.py.
 */
int32_t s_hann_q15[kFrameLength];
int32_t s_twiddle_re[kFftLength / 2];
int32_t s_twiddle_im[kFftLength / 2];
#if TINYML_FEATURE_MEAN_NORM
float s_logmel[kFrames * kMelBins];   /* 6,3 KB: log-mel antes da normalizacao */
#endif
/*
 * Banco mel esparso: cada bin do espectro so cai em no maximo 2 filtros
 * triangulares vizinhos. Antes havia uma matriz densa 257x32 (33 KB de RAM e
 * 8224 multiplicacoes por frame); agora sao no maximo 514. O ESP32-C6 nao tem
 * FPU, entao cada multiplicacao em float e emulada em software.
 */
struct MelTap {
    int8_t band;     // -1 = sem filtro
    float weight;
};
MelTap s_mel_taps[kSpectrumBins][2];
int64_t s_last_feature_us = 0;
int64_t s_last_invoke_us = 0;
int32_t s_fft_real[kFftLength];
int32_t s_fft_imag[kFftLength];
float s_probability_history[kHistorySize];

const tflite::Model *s_model = nullptr;
tflite::MicroInterpreter *s_interpreter = nullptr;
TfLiteTensor *s_input = nullptr;
TfLiteTensor *s_output = nullptr;
bool s_initialized = false;
uint8_t s_history_head = 0;
uint8_t s_history_count = 0;

tinyml_risk_status_t s_status = {};
portMUX_TYPE s_status_mux = portMUX_INITIALIZER_UNLOCKED;

float hertz_to_mel(float hertz)
{
    return 1127.0f * logf(1.0f + hertz / 700.0f);
}

void prepare_hann_window()
{
    /* tf.signal.hann_window usa periodic=True por padrao. */
    for (int n = 0; n < kFrameLength; ++n) {
        const double h = 0.5 - 0.5 * cos((2.0 * M_PI * n) / kFrameLength);
        s_hann_q15[n] = static_cast<int32_t>(lround(h * 32768.0));
    }
    for (int k = 0; k < kFftLength / 2; ++k) {
        const double a = -2.0 * M_PI * k / kFftLength;
        s_twiddle_re[k] = static_cast<int32_t>(llround(cos(a) * 1073741824.0));
        s_twiddle_im[k] = static_cast<int32_t>(llround(sin(a) * 1073741824.0));
    }
}

void prepare_mel_filterbank()
{
    const float lower_mel = hertz_to_mel(kLowerHz);
    const float upper_mel = hertz_to_mel(kUpperHz);
    float edges[kMelBins + 2];

    for (int i = 0; i < kMelBins + 2; ++i) {
        edges[i] = lower_mel
            + (upper_mel - lower_mel) * static_cast<float>(i)
                / static_cast<float>(kMelBins + 1);
    }

    for (int k = 0; k < kSpectrumBins; ++k) {
        const float hertz = static_cast<float>(k * kSampleRate) / kFftLength;
        const float mel = hertz_to_mel(hertz);
        int taps = 0;
        s_mel_taps[k][0] = {-1, 0.0f};
        s_mel_taps[k][1] = {-1, 0.0f};

        for (int band = 0; band < kMelBins; ++band) {
            const float lower = (mel - edges[band])
                / (edges[band + 1] - edges[band]);
            const float upper = (edges[band + 2] - mel)
                / (edges[band + 2] - edges[band + 1]);
            const float weight = fmaxf(0.0f, fminf(lower, upper));
            if (weight > 0.0f && taps < 2) {
                /* 2^-38: potencia do FFT em (1/16 LSB)^2 -> escala do treino */
                s_mel_taps[k][taps++] = {static_cast<int8_t>(band),
                                         ldexpf(weight, -38)};
            }
        }
    }
}

void fft_512()
{
    for (unsigned i = 1, j = 0; i < kFftLength; ++i) {
        unsigned bit = kFftLength >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;

        if (i < j) {
            const int32_t tmp_real = s_fft_real[i];
            const int32_t tmp_imag = s_fft_imag[i];
            s_fft_real[i] = s_fft_real[j];
            s_fft_imag[i] = s_fft_imag[j];
            s_fft_real[j] = tmp_real;
            s_fft_imag[j] = tmp_imag;
        }
    }

    for (unsigned length = 2; length <= kFftLength; length <<= 1) {
        const unsigned half = length / 2;
        const unsigned tw_step = kFftLength / length;

        for (unsigned start = 0; start < kFftLength; start += length) {
            for (unsigned j = 0; j < half; ++j) {
                const unsigned even = start + j;
                const unsigned odd = even + half;
                const int32_t w_real = s_twiddle_re[j * tw_step];
                const int32_t w_imag = s_twiddle_im[j * tw_step];
                const int64_t o_re = s_fft_real[odd];
                const int64_t o_im = s_fft_imag[odd];
                const int32_t odd_real = static_cast<int32_t>(
                    (o_re * w_real - o_im * w_imag + (1LL << 29)) >> 30);
                const int32_t odd_imag = static_cast<int32_t>(
                    (o_re * w_imag + o_im * w_real + (1LL << 29)) >> 30);
                const int32_t even_real = s_fft_real[even];
                const int32_t even_imag = s_fft_imag[even];

                s_fft_real[even] = even_real + odd_real;
                s_fft_imag[even] = even_imag + odd_imag;
                s_fft_real[odd] = even_real - odd_real;
                s_fft_imag[odd] = even_imag - odd_imag;
            }
        }
    }
}

int8_t quantize_feature(float value)
{
    const float scale = s_input->params.scale;
    const int zero_point = s_input->params.zero_point;
    int32_t quantized = static_cast<int32_t>(lrintf(value / scale)) + zero_point;

    if (quantized > INT8_MAX) {
        quantized = INT8_MAX;
    } else if (quantized < INT8_MIN) {
        quantized = INT8_MIN;
    }

    return static_cast<int8_t>(quantized);
}

void extract_logmel(const int16_t *pcm)
{
    int feature_index = 0;

    for (int frame = 0; frame < kFrames; ++frame) {
        const int offset = frame * kFrameStep;

        for (int i = 0; i < kFftLength; ++i) {
            /* Q4: amostra * Hann(Q15) >> 11, arredondado */
            s_fft_real[i] = (i < kFrameLength)
                ? ((static_cast<int32_t>(pcm[offset + i]) * s_hann_q15[i] + (1 << 10)) >> 11)
                : 0;
            s_fft_imag[i] = 0;
        }

        fft_512();

        float mel_energy[kMelBins] = {};
        for (int k = 0; k < kSpectrumBins; ++k) {
            const float re = static_cast<float>(s_fft_real[k]);
            const float im = static_cast<float>(s_fft_imag[k]);
            const float power = re * re + im * im;

            for (int t = 0; t < 2; ++t) {
                const MelTap &tap = s_mel_taps[k][t];
                if (tap.band >= 0) {
                    mel_energy[tap.band] += power * tap.weight;
                }
            }
        }

        for (int band = 0; band < kMelBins; ++band) {
            const float logmel = logf(mel_energy[band] + kLogFloor);
#if TINYML_FEATURE_MEAN_NORM
            s_logmel[feature_index++] = logmel;
#else
            s_input->data.int8[feature_index++] = quantize_feature(logmel);
#endif
        }
    }

#if TINYML_FEATURE_MEAN_NORM
    /*
     * V7: subtrai a media global da janela (um escalar). Torna a entrada
     * independente do ganho/volume: o mesmo som perto ou longe do aparelho
     * gera a mesma imagem. Igual a features_v7() em ml/train_v7.py.
     */
    float mean = 0.0f;
    for (int i = 0; i < kFrames * kMelBins; ++i) {
        mean += s_logmel[i];
    }
    mean /= static_cast<float>(kFrames * kMelBins);
    for (int i = 0; i < kFrames * kMelBins; ++i) {
        s_input->data.int8[i] = quantize_feature(s_logmel[i] - mean);
    }
#endif
}

bool tensor_shape_is(const TfLiteTensor *tensor, int d0, int d1, int d2, int d3)
{
    return tensor != nullptr
        && tensor->dims != nullptr
        && tensor->dims->size == 4
        && tensor->dims->data[0] == d0
        && tensor->dims->data[1] == d1
        && tensor->dims->data[2] == d2
        && tensor->dims->data[3] == d3;
}

void update_temporal_decision(float probability)
{
    s_probability_history[s_history_head] = probability;
    s_history_head = (s_history_head + 1U) % kHistorySize;
    if (s_history_count < kHistorySize) {
        ++s_history_count;
    }

    const bool was_active = s_status.risk_active;
    const float vote_threshold = was_active ? kRiskOffThreshold : kRiskOnThreshold;
    uint8_t votes = 0;
    float sum = 0.0f;

    for (uint8_t i = 0; i < s_history_count; ++i) {
        sum += s_probability_history[i];
        if (s_probability_history[i] >= vote_threshold) {
            ++votes;
        }
    }

    bool is_active = was_active;
    if (!was_active && s_history_count >= kRiskOnVotes && votes >= kRiskOnVotes) {
        is_active = true;
    } else if (was_active && s_history_count == kHistorySize && votes < kRiskKeepVotes) {
        is_active = false;
    }

    tinyml_risk_status_t next = {};
    next.probability = probability;
    next.history_average = sum / static_cast<float>(s_history_count);
    next.risk_active = is_active;
    next.positive_votes = votes;
    next.history_count = s_history_count;
    next.inference_count = s_status.inference_count + 1U;
    next.feature_us = static_cast<uint32_t>(s_last_feature_us);
    next.invoke_us = static_cast<uint32_t>(s_last_invoke_us);

    portENTER_CRITICAL(&s_status_mux);
    s_status = next;
    portEXIT_CRITICAL(&s_status_mux);

    ESP_LOGI(TAG,
             "p=%.3f media=%.3f votos=%u/%u limite=%.3f estado=%s",
             probability,
             next.history_average,
             next.positive_votes,
             next.history_count,
             vote_threshold,
             next.risk_active ? "RISCO" : "NORMAL");

    if (is_active != was_active) {
        ESP_LOGW(TAG, "%s",
                 is_active
                     ? ">>> RISCO CONFIRMADO <<<"
                     : ">>> RISCO ENCERRADO (histerese) <<<");
    }
}

}  // namespace

extern "C" esp_err_t tinyml_runtime_init(void)
{
    if (s_initialized) {
        return ESP_OK;
    }

    s_model = tflite::GetModel(g_model);
    if (s_model == nullptr || s_model->version() != TFLITE_SCHEMA_VERSION) {
        ESP_LOGE(TAG, "Modelo ausente ou schema TFLite incompativel");
        return ESP_ERR_INVALID_VERSION;
    }

    static tflite::MicroMutableOpResolver<5> resolver;
    if (resolver.AddConv2D() != kTfLiteOk
        || resolver.AddDepthwiseConv2D() != kTfLiteOk
        || resolver.AddMean() != kTfLiteOk
        || resolver.AddFullyConnected() != kTfLiteOk
        || resolver.AddLogistic() != kTfLiteOk) {
        ESP_LOGE(TAG, "Falha registrando operacoes TFLite");
        return ESP_FAIL;
    }

    static tflite::MicroInterpreter interpreter(
        s_model, resolver, s_tensor_arena, kTensorArenaBytes);
    s_interpreter = &interpreter;

    if (s_interpreter->AllocateTensors() != kTfLiteOk) {
        ESP_LOGE(TAG, "Arena TFLite insuficiente (%u bytes)",
                 static_cast<unsigned>(kTensorArenaBytes));
        return ESP_ERR_NO_MEM;
    }

    s_input = s_interpreter->input(0);
    s_output = s_interpreter->output(0);

    if (s_input == nullptr || s_input->type != kTfLiteInt8
        || !tensor_shape_is(s_input, 1, kFrames, kMelBins, 1)) {
        ESP_LOGE(TAG, "Entrada inesperada; esperado INT8 [1,49,32,1]");
        return ESP_ERR_INVALID_SIZE;
    }

    if (s_output == nullptr || s_output->type != kTfLiteInt8
        || s_output->dims == nullptr || s_output->dims->size != 2
        || s_output->dims->data[0] != 1 || s_output->dims->data[1] != 1) {
        ESP_LOGE(TAG, "Saida inesperada; esperado INT8 [1,1]");
        return ESP_ERR_INVALID_SIZE;
    }

    if (s_input->params.scale <= 0.0f || s_output->params.scale <= 0.0f) {
        ESP_LOGE(TAG, "Parametros de quantizacao invalidos");
        return ESP_ERR_INVALID_ARG;
    }

    prepare_hann_window();
    prepare_mel_filterbank();
    memset(s_probability_history, 0, sizeof(s_probability_history));
    memset(&s_status, 0, sizeof(s_status));
    s_history_head = 0;
    s_history_count = 0;
    s_initialized = true;

ESP_LOGI(
    TAG,
    "%s pronto: modelo=%u bytes, arena usada=%u/%u, entrada=(%.9f,%d), saida=(%.9f,%d)",
    kModelName,
    g_model_len,
    static_cast<unsigned>(s_interpreter->arena_used_bytes()),
    static_cast<unsigned>(kTensorArenaBytes),
    s_input->params.scale,
    static_cast<int>(s_input->params.zero_point),
    s_output->params.scale,
    static_cast<int>(s_output->params.zero_point)
);

ESP_LOGI(
    TAG,
    "Decisao: liga com %u/%u >= %.3f; "
    "mantem com %u/%u >= %.3f",
    kRiskOnVotes,
    kHistorySize,
    kRiskOnThreshold,
    kRiskKeepVotes,
    kHistorySize,
    kRiskOffThreshold);

return ESP_OK;
}

extern "C" esp_err_t tinyml_runtime_infer_pcm16(
    const int16_t *pcm,
    size_t sample_count)
{
    if (!s_initialized || s_interpreter == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }
    if (pcm == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (sample_count != kAudioSamples) {
        return ESP_ERR_INVALID_SIZE;
    }

    const int64_t t0 = esp_timer_get_time();
    extract_logmel(pcm);
    const int64_t t1 = esp_timer_get_time();

    if (s_interpreter->Invoke() != kTfLiteOk) {
        ESP_LOGE(TAG, "Invoke falhou");
        return ESP_FAIL;
    }
    const int64_t t2 = esp_timer_get_time();
    s_last_feature_us = t1 - t0;
    s_last_invoke_us = t2 - t1;

    float probability =
        (static_cast<int>(s_output->data.int8[0]) - s_output->params.zero_point)
        * s_output->params.scale;
    probability = fminf(1.0f, fmaxf(0.0f, probability));
    update_temporal_decision(probability);
    return ESP_OK;
}

extern "C" void tinyml_runtime_reset_history(void)
{
    memset(s_probability_history, 0, sizeof(s_probability_history));
    s_history_head = 0;
    s_history_count = 0;
}

extern "C" esp_err_t tinyml_runtime_get_status(tinyml_risk_status_t *out_status)
{
    if (out_status == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    portENTER_CRITICAL(&s_status_mux);
    *out_status = s_status;
    portEXIT_CRITICAL(&s_status_mux);
    return ESP_OK;
}

