#include "encoder.h"
#include "config.h"
#include "globals.h"
#include "driver/pulse_cnt.h"

bool encoderBeginPcnt() {
  if (g_pcntOk) return true;
  if (g_pcntUnit) return false;

  pinMode(ENCODER_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_B_PIN, INPUT_PULLUP);

  pcnt_unit_config_t ucfg = {};
  ucfg.low_limit  = -32767;
  ucfg.high_limit = 32767;
  if (pcnt_new_unit(&ucfg, &g_pcntUnit) != ESP_OK) {
    g_pcntUnit = nullptr;
    return false;
  }

  pcnt_glitch_filter_config_t fcfg = {};
  fcfg.max_glitch_ns = 10000;
  if (pcnt_unit_set_glitch_filter(g_pcntUnit, &fcfg) != ESP_OK) return false;

  pcnt_chan_config_t ca = {};
  ca.edge_gpio_num  = ENCODER_A_PIN;
  ca.level_gpio_num = ENCODER_B_PIN;

  pcnt_chan_config_t cb = {};
  cb.edge_gpio_num  = ENCODER_B_PIN;
  cb.level_gpio_num = ENCODER_A_PIN;

  if (pcnt_new_channel(g_pcntUnit, &ca, &g_pcntChA) != ESP_OK) return false;
  if (pcnt_new_channel(g_pcntUnit, &cb, &g_pcntChB) != ESP_OK) return false;

  if (pcnt_channel_set_edge_action(g_pcntChA, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE) != ESP_OK) return false;
  if (pcnt_channel_set_level_action(g_pcntChA, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) return false;
  if (pcnt_channel_set_edge_action(g_pcntChB, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE) != ESP_OK) return false;
  if (pcnt_channel_set_level_action(g_pcntChB, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE) != ESP_OK) return false;

  if (pcnt_unit_enable(g_pcntUnit) != ESP_OK) return false;
  if (pcnt_unit_clear_count(g_pcntUnit) != ESP_OK) return false;
  if (pcnt_unit_start(g_pcntUnit) != ESP_OK) return false;

  g_pcntOk = true;
  return true;
}

long readEncoderSafe() {
  if (!g_pcntOk) return 0;
  portENTER_CRITICAL(&g_encMux);
  int raw = 0;
  pcnt_unit_get_count(g_pcntUnit, &raw);
  if (raw > 16000 || raw < -16000) {
    g_encBase += raw;
    pcnt_unit_clear_count(g_pcntUnit);
    raw = 0;
  }
  long val = g_encBase + (long)raw;
  portEXIT_CRITICAL(&g_encMux);
  return val;
}

void resetEncoderZero() {
  if (!g_pcntOk) return;
  portENTER_CRITICAL(&g_encMux);
  g_encBase = 0;
  pcnt_unit_clear_count(g_pcntUnit);
  portEXIT_CRITICAL(&g_encMux);
}
