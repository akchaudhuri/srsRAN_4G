/**
 * Copyright 2013-2023 Software Radio Systems Limited
 *
 * This file is part of srsRAN.
 *
 * srsRAN is free software: you can redistribute it and/or modify
 * it under the terms of the GNU Affero General Public License as
 * published by the Free Software Foundation, either version 3 of
 * the License, or (at your option) any later version.
 *
 * srsRAN is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU Affero General Public License for more details.
 *
 * A copy of the GNU Affero General Public License can be found in
 * the LICENSE file in the top-level directory of this distribution
 * and at http://www.gnu.org/licenses/.
 *
 */
#include "srsran/phy/phch/csi.h"
#include "srsran/phy/utils/bit.h"
#include "srsran/phy/utils/debug.h"
#include "srsran/phy/utils/vector.h"
#include <math.h>

#define CSI_WIDEBAND_CSI_NOF_BITS 4

#define CSI_DEFAULT_ALPHA 0.5f

#define CSI_DEFAULT_FIRST_REPORT_MARGIN_DB 3.0f

/// Spectral efficiency (bit/RE) of each CQI entry, TS 38.214 Tables 5.2.2.1-2, 5.2.2.1-3 and 5.2.2.1-4 (CQI 1..15)
static const float csi_cqi_se[3][15] = {
    // Table 1 (64QAM)
    {0.1523f, 0.2344f, 0.3770f, 0.6016f, 0.8770f, 1.1758f, 1.4766f, 1.9141f, 2.4063f, 2.7305f, 3.3223f, 3.9023f,
     4.5234f, 5.1152f, 5.5547f},
    // Table 2 (256QAM)
    {0.1523f, 0.3770f, 0.8770f, 1.4766f, 1.9141f, 2.4063f, 2.7305f, 3.3223f, 3.9023f, 4.5234f, 5.1152f, 5.5547f,
     6.2266f, 6.9141f, 7.4063f},
    // Table 3 (low SE)
    {0.0586f, 0.0977f, 0.1523f, 0.2344f, 0.3770f, 0.6016f, 0.8770f, 1.1758f, 1.4766f, 1.9141f, 2.4063f, 2.7305f,
     3.3223f, 3.9023f, 4.5234f},
};

/// Measured implementation loss: 10 % first-transmission BLER point minus the Shannon SNR, AWGN, per-RE SINR (Advaya
/// testbed, srsUE over ZMQ). One point per measured MCS of the 64QAM table, by spectral efficiency. The loss grows with
/// the code rate (R 0.64 -> 0.93: 2.4 -> 5.4 dB), so a constant loss cannot be extrapolated to the top CQIs. It also
/// steps up where the modulation changes at almost the same SE: by 1.0 dB from QPSK (MCS 8) to low-rate 16QAM
/// (MCS 10), and by 0.7 dB from 16QAM (MCS 16) to low-rate 64QAM (MCS 18). MCS 6, 8 and 10 became measurable once the
/// UE kept sync below 5 dB (PBCH failure hysteresis); MCS 4 and below still are not (the link ends on missed DCIs first).
static const float csi_loss_se[] = {0.8770f, 1.1758f, 1.3281f, 2.5703f, 2.7305f, 3.9023f, 4.5234f, 5.1152f, 5.5547f};
///< MCS 6, 8, 10, 16, 18, 22, 24, 26, 28
static const float csi_loss_db[] = {2.54f, 2.09f, 3.09f, 2.36f, 3.03f, 2.80f, 3.69f, 4.23f, 5.42f};
#define CSI_LOSS_NOF_POINTS (sizeof(csi_loss_se) / sizeof(csi_loss_se[0]))

/// Loss at a spectral efficiency: linear in SE between measured points, held at the end points outside them
static float csi_loss_db_at(float se)
{
  if (se <= csi_loss_se[0]) {
    return csi_loss_db[0];
  }
  for (uint32_t i = 1; i < CSI_LOSS_NOF_POINTS; i++) {
    if (se <= csi_loss_se[i]) {
      return csi_loss_db[i - 1] + (se - csi_loss_se[i - 1]) * (csi_loss_db[i] - csi_loss_db[i - 1]) /
                                      (csi_loss_se[i] - csi_loss_se[i - 1]);
    }
  }
  return csi_loss_db[CSI_LOSS_NOF_POINTS - 1];
}

float srsran_csi_cqi_snr_threshold_db(srsran_csi_cqi_table_t table, uint32_t cqi)
{
  if ((uint32_t)table > (uint32_t)SRSRAN_CSI_CQI_TABLE_3 || cqi < 1 || cqi > 15) {
    return NAN;
  }
  float se = csi_cqi_se[table][cqi - 1];
  return 10.0f * log10f(powf(2.0f, se) - 1.0f) + csi_loss_db_at(se);
}

uint32_t srsran_csi_sinr_to_cqi(srsran_csi_cqi_table_t table, float sinr_db)
{
  if ((uint32_t)table > (uint32_t)SRSRAN_CSI_CQI_TABLE_3 || isnan(sinr_db)) {
    return 0;
  }
  uint32_t cqi = 0;
  for (uint32_t i = 1; i <= 15; i++) {
    if (sinr_db >= srsran_csi_cqi_snr_threshold_db(table, i)) {
      cqi = i;
    }
  }
  return cqi;
}

/// Kept for compatibility: SNRI to CQI conversion
uint32_t csi_snri_db_to_cqi(srsran_csi_cqi_table_t table, float snri_db)
{
  return srsran_csi_sinr_to_cqi(table, snri_db);
}

// Implements CSI report triggers
static bool csi_report_trigger(const srsran_csi_hl_report_cfg_t* cfg, uint32_t slot_idx)
{
  switch (cfg->type) {
    case SRSRAN_CSI_REPORT_TYPE_PERIODIC:
      return (slot_idx + cfg->periodic.period - cfg->periodic.offset) % cfg->periodic.period == 0;
    default:; // Do nothing
  }
  return false;
}

/// A measurement is valid once at least one CSI-RS (or CSI-IM) resource has been measured into it
static bool csi_measurement_valid(const srsran_csi_channel_measurements_t* m)
{
  return m != NULL && m->K_csi_rs > 0;
}

static void csi_wideband_cri_ri_pmi_cqi_quantify(const srsran_csi_hl_report_cfg_t*        cfg,
                                                 const srsran_csi_channel_measurements_t* channel_meas,
                                                 const srsran_csi_channel_measurements_t* interf_meas,
                                                 const srsran_csi_quantify_cfg_t*         q,
                                                 srsran_csi_report_value_t*               report_value,
                                                 srsran_csi_quantify_info_t*              info)
{
  srsran_csi_sinr_source_t source  = SRSRAN_CSI_SINR_SOURCE_NONE;
  float                    sinr_db = NAN;

  if (csi_measurement_valid(channel_meas) && isfinite(channel_meas->wideband_rsrp_dBm)) {
    if (csi_measurement_valid(interf_meas) && isfinite(interf_meas->wideband_epre_dBm)) {
      // Channel RSRP over CSI-IM EPRE (both per resource element)
      source  = SRSRAN_CSI_SINR_SOURCE_IM;
      sinr_db = channel_meas->wideband_rsrp_dBm - interf_meas->wideband_epre_dBm;
    } else if (isfinite(channel_meas->wideband_snr_db)) {
      // No CSI-IM measurement: NZP-CSI-RS own SNR estimate
      source  = SRSRAN_CSI_SINR_SOURCE_NZP;
      sinr_db = channel_meas->wideband_snr_db;
    }
  }

  // First report, before any CSI-RS measurement: SSB SNR minus margin
  if (source == SRSRAN_CSI_SINR_SOURCE_NONE && isfinite(q->ssb_snr_db)) {
    source  = SRSRAN_CSI_SINR_SOURCE_SSB;
    sinr_db = q->ssb_snr_db - q->first_report_margin_db;
  }

  uint32_t cqi = 1; // No measurement at all
  if (source != SRSRAN_CSI_SINR_SOURCE_NONE) {
    cqi = srsran_csi_sinr_to_cqi(cfg->cqi_table, sinr_db + q->snr_to_cqi_offset_db);
  }
  uint32_t cqi_max = (q->cqi_max >= 1 && q->cqi_max <= 15) ? q->cqi_max : 15;
  if (cqi > cqi_max) {
    cqi = cqi_max;
  }

  // Fill quantified values
  report_value->wideband_cri_ri_pmi_cqi.cqi = cqi;
  report_value->wideband_cri_ri_pmi_cqi.ri  = 0;
  report_value->wideband_cri_ri_pmi_cqi.pmi = 0;

  if (info != NULL) {
    info->source  = source;
    info->sinr_db = sinr_db;
    info->cqi     = cqi;
  }
}

static uint32_t csi_wideband_cri_ri_pmi_cqi_nof_bits(const srsran_csi_report_cfg_t* cfg)
{
  // Compute number of bits for CRI
  uint32_t nof_bits_cri = 0;
  if (cfg->K_csi_rs > 0) {
    nof_bits_cri = (uint32_t)ceilf(log2f((float)cfg->K_csi_rs));
  }

  switch (cfg->nof_ports) {
    case 1:
      return CSI_WIDEBAND_CSI_NOF_BITS + nof_bits_cri;
    default:
      ERROR("Invalid or not implemented number of ports (%d)", cfg->nof_ports);
  }
  return 0;
}

static uint32_t csi_wideband_cri_ri_pmi_cqi_pack(const srsran_csi_report_cfg_t*   cfg,
                                                 const srsran_csi_report_value_t* value,
                                                 uint8_t*                         o_csi1)
{
  // Compute number of bits for CRI
  uint32_t nof_bits_cri = 0;
  if (cfg->K_csi_rs > 0) {
    nof_bits_cri = (uint32_t)ceilf(log2f((float)cfg->K_csi_rs));
  }

  // Write wideband CQI
  srsran_bit_unpack(value->wideband_cri_ri_pmi_cqi.cqi, &o_csi1, CSI_WIDEBAND_CSI_NOF_BITS);

  // Compute number of bits for CRI and write
  srsran_bit_unpack(value->cri, &o_csi1, nof_bits_cri);

  return nof_bits_cri + CSI_WIDEBAND_CSI_NOF_BITS;
}

static uint32_t csi_wideband_cri_ri_pmi_cqi_unpack(const srsran_csi_report_cfg_t* cfg,
                                                   uint8_t*                       o_csi1,
                                                   srsran_csi_report_value_t*     value)
{
  // Compute number of bits for CRI
  uint32_t nof_bits_cri = 0;
  if (cfg->K_csi_rs > 0) {
    nof_bits_cri = (uint32_t)ceilf(log2f((float)cfg->K_csi_rs));
  }

  // Write wideband CQI
  value->wideband_cri_ri_pmi_cqi.cqi = srsran_bit_pack(&o_csi1, CSI_WIDEBAND_CSI_NOF_BITS);

  // Compute number of bits for CRI and write
  value->cri = srsran_bit_pack(&o_csi1, nof_bits_cri);

  return nof_bits_cri + CSI_WIDEBAND_CSI_NOF_BITS;
}

static uint32_t csi_none_nof_bits(const srsran_csi_report_cfg_t* cfg)
{
  return cfg->K_csi_rs;
}

static uint32_t
csi_none_pack(const srsran_csi_report_cfg_t* cfg, const srsran_csi_report_value_t* value, uint8_t* o_csi1)
{
  srsran_vec_u8_copy(o_csi1, (uint8_t*)value->none, cfg->K_csi_rs);

  return cfg->K_csi_rs;
}

static uint32_t
csi_none_unpack(const srsran_csi_report_cfg_t* cfg, const uint8_t* o_csi1, srsran_csi_report_value_t* value)
{
  srsran_vec_u8_copy((uint8_t*)value->none, o_csi1, cfg->K_csi_rs);

  return cfg->K_csi_rs;
}

int srsran_csi_new_nzp_csi_rs_measurement(
    const srsran_csi_hl_resource_cfg_t       csi_resources[SRSRAN_CSI_MAX_NOF_RESOURCES],
    srsran_csi_channel_measurements_t        measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
    const srsran_csi_channel_measurements_t* new_measure,
    uint32_t                                 nzp_csi_rs_id)
{
  if (csi_resources == NULL || measurements == NULL || new_measure == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  // Iterate all resources
  for (uint32_t res_idx = 0; res_idx < SRSRAN_CSI_MAX_NOF_RESOURCES; res_idx++) {
    // Skip resource is set to none
    if (csi_resources[res_idx].type != SRSRAN_CSI_HL_RESOURCE_CFG_TYPE_NZP_CSI_RS_SSB) {
      continue;
    }

    // Look for the NZP-CSI reource set
    bool present = false;
    uint32_t nof_sets = SRSRAN_MIN(csi_resources[res_idx].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list_count,
                                   SRSRAN_CSI_MAX_NOF_NZP_CSI_RS_RESOURCE_SETS_X_CONFIG);
    for (uint32_t i = 0; i < nof_sets && !present; i++) {
      if (csi_resources[res_idx].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list[i] == nzp_csi_rs_id) {
        present = true;
      }
    }

    // Skip Resource if it does not contain the NZP-CSI-RS set
    if (!present) {
      continue;
    }

    // Filter measurements
    measurements[res_idx].wideband_rsrp_dBm =
        SRSRAN_VEC_SAFE_EMA(new_measure->wideband_rsrp_dBm, measurements[res_idx].wideband_rsrp_dBm, CSI_DEFAULT_ALPHA);
    measurements[res_idx].wideband_epre_dBm =
        SRSRAN_VEC_SAFE_EMA(new_measure->wideband_epre_dBm, measurements[res_idx].wideband_epre_dBm, CSI_DEFAULT_ALPHA);
    measurements[res_idx].wideband_snr_db =
        SRSRAN_VEC_SAFE_EMA(new_measure->wideband_snr_db, measurements[res_idx].wideband_snr_db, CSI_DEFAULT_ALPHA);

    // Force rest
    measurements[res_idx].cri      = new_measure->cri;
    measurements[res_idx].K_csi_rs = new_measure->K_csi_rs;
  }

  return SRSRAN_SUCCESS;
}

int srsran_csi_new_csi_im_measurement(const srsran_csi_hl_resource_cfg_t csi_resources[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                      srsran_csi_channel_measurements_t  measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                      const srsran_csi_channel_measurements_t* new_measure,
                                      uint32_t                                 csi_im_set_id)
{
  if (csi_resources == NULL || measurements == NULL || new_measure == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  for (uint32_t res_idx = 0; res_idx < SRSRAN_CSI_MAX_NOF_RESOURCES; res_idx++) {
    if (csi_resources[res_idx].type != SRSRAN_CSI_HL_RESOURCE_CFG_TYPE_IM) {
      continue;
    }

    bool     present = false;
    uint32_t count   = SRSRAN_MIN(csi_resources[res_idx].csi_im.resource_set_id_list_count,
                                SRSRAN_CSI_MAX_NOF_CSI_IM_RESOURCE_SETS_X_CONFIG);
    for (uint32_t i = 0; i < count && !present; i++) {
      present = (csi_resources[res_idx].csi_im.resource_set_id_list[i] == csi_im_set_id);
    }
    if (!present) {
      continue;
    }

    // Average in dB, like the NZP-CSI-RS measurements. The first measurement replaces the zero-initialised value.
    if (measurements[res_idx].K_csi_rs == 0) {
      measurements[res_idx].wideband_epre_dBm = new_measure->wideband_epre_dBm;
    } else {
      measurements[res_idx].wideband_epre_dBm =
          SRSRAN_VEC_EMA(new_measure->wideband_epre_dBm, measurements[res_idx].wideband_epre_dBm, CSI_DEFAULT_ALPHA);
    }
    measurements[res_idx].wideband_rsrp_dBm = NAN;
    measurements[res_idx].wideband_snr_db   = NAN;
    measurements[res_idx].cri               = new_measure->cri;
    measurements[res_idx].K_csi_rs          = new_measure->K_csi_rs;
    measurements[res_idx].nof_ports         = 1;
  }

  return SRSRAN_SUCCESS;
}

int srsran_csi_reports_generate(const srsran_csi_hl_cfg_t* cfg,
                                const srsran_slot_cfg_t*   slot_cfg,
                                srsran_csi_report_cfg_t    report_cfg[SRSRAN_CSI_SLOT_MAX_NOF_REPORT])
{
  uint32_t count = 0;

  // Check inputs
  if (cfg == NULL || report_cfg == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  // Make sure report configuration is initialised to zero
  SRSRAN_MEM_ZERO(report_cfg, srsran_csi_report_cfg_t, SRSRAN_CSI_SLOT_MAX_NOF_REPORT);

  // Iterate every possible configured CSI report
  for (uint32_t i = 0; i < SRSRAN_CSI_MAX_NOF_REPORT; i++) {
    // Skip if report is not configured or triggered
    if (!csi_report_trigger(&cfg->reports[i], slot_cfg->idx)) {
      continue;
    }

    if (count >= SRSRAN_CSI_SLOT_MAX_NOF_REPORT) {
      ERROR("The number of CSI reports in the slot (%d) exceeds the maximum (%d)",
            count++,
            SRSRAN_CSI_SLOT_MAX_NOF_REPORT);
      return SRSRAN_ERROR;
    }

    // Configure report
    report_cfg[count].cfg       = cfg->reports[i];
    report_cfg[count].nof_ports = 1;
    report_cfg[count].K_csi_rs  = 1;
    report_cfg[count].has_part2 = false;
    count++;
  }

  return (int)count;
}

int srsran_csi_reports_quantify_cfg(const srsran_csi_report_cfg_t           reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                                    const srsran_csi_channel_measurements_t measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                    const srsran_csi_quantify_cfg_t*        cfg,
                                    srsran_csi_report_value_t               report_value[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                                    srsran_csi_quantify_info_t              info[SRSRAN_CSI_SLOT_MAX_NOF_REPORT])
{
  const srsran_csi_quantify_cfg_t default_cfg = {
      .snr_to_cqi_offset_db = 0.0f, .first_report_margin_db = CSI_DEFAULT_FIRST_REPORT_MARGIN_DB, .cqi_max = 15,
      .ssb_snr_db = NAN};
  if (cfg == NULL) {
    cfg = &default_cfg;
  }

  uint32_t count = 0;

  // Check inputs
  if (reports == NULL || measurements == NULL || report_value == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  // Iterate every possible configured CSI report
  for (uint32_t i = 0; i < SRSRAN_CSI_SLOT_MAX_NOF_REPORT; i++) {
    // If the report is the last one, break
    if (reports[i].cfg.type == SRSRAN_CSI_REPORT_TYPE_NONE) {
      break;
    }

    // Select channel measurement
    uint32_t channel_meas_id = reports[i].cfg.channel_meas_id;
    if (channel_meas_id >= SRSRAN_CSI_MAX_NOF_RESOURCES) {
      ERROR("Channel measurement ID (%d) is out of range", channel_meas_id);
      return SRSRAN_ERROR;
    }
    const srsran_csi_channel_measurements_t* channel_meas = &measurements[channel_meas_id];

    // Select interference measurement
    const srsran_csi_channel_measurements_t* interf_meas = NULL;
    if (reports[i].cfg.interf_meas_present) {
      uint32_t interf_meas_id = reports[i].cfg.interf_meas_id;
      if (interf_meas_id >= SRSRAN_CSI_MAX_NOF_RESOURCES) {
        ERROR("Interference measurement ID (%d) is out of range", interf_meas_id);
        return SRSRAN_ERROR;
      }
      interf_meas = &measurements[interf_meas_id];
    }

    // Quantify measurements according to frequency and quantity configuration
    if (reports[i].cfg.freq_cfg == SRSRAN_CSI_REPORT_FREQ_WIDEBAND &&
        reports[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI) {
      csi_wideband_cri_ri_pmi_cqi_quantify(
          &reports[i].cfg, channel_meas, interf_meas, cfg, &report_value[count], info != NULL ? &info[count] : NULL);
      count++;
    } else {
      ; // Ignore other types
    }
  }

  return (int)count;
}

int srsran_csi_reports_quantify(const srsran_csi_report_cfg_t           reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                                const srsran_csi_channel_measurements_t measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                srsran_csi_report_value_t               report_value[SRSRAN_CSI_SLOT_MAX_NOF_REPORT])
{
  return srsran_csi_reports_quantify_cfg(reports, measurements, NULL, report_value, NULL);
}

int srsran_csi_part1_nof_bits(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports)
{
  uint32_t count = 0;

  // Check input pointer
  if (report_list == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  // Iterate all report configurations
  for (uint32_t i = 0; i < nof_reports; i++) {
    const srsran_csi_report_cfg_t* report = &report_list[i];
    if (report->cfg.quantity && report->cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI) {
      count += csi_wideband_cri_ri_pmi_cqi_nof_bits(report);
    } else if (report->cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_NONE) {
      count += csi_none_nof_bits(report);
    }
  }

  return (int)count;
}

int srsran_csi_part2_nof_bits(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports)
{
  uint32_t count = 0;

  // Check input pointer
  if (report_list == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  return (int)count;
}

bool srsran_csi_has_part2(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports)
{
  if (report_list == NULL || nof_reports == 0) {
    return false;
  }

  for (uint32_t i = 0; i < nof_reports; i++) {
    if (report_list[i].has_part2) {
      return true;
    }
  }
  return false;
}

int srsran_csi_part1_pack(const srsran_csi_report_cfg_t*   report_cfg,
                          const srsran_csi_report_value_t* report_value,
                          uint32_t                         nof_reports,
                          uint8_t*                         o_csi1,
                          uint32_t                         max_o_csi1)
{
  uint32_t count = 0;

  if (report_cfg == NULL || report_value == NULL || o_csi1 == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  int n = srsran_csi_part1_nof_bits(report_cfg, nof_reports);
  if (n > (int)max_o_csi1) {
    ERROR("The maximum number of CSI bits (%d) is not enough to accommodate %d bits", max_o_csi1, n);
    return SRSRAN_ERROR;
  }

  for (uint32_t i = 0; i < nof_reports && count < max_o_csi1; i++) {
    if (report_cfg[i].cfg.freq_cfg == SRSRAN_CSI_REPORT_FREQ_WIDEBAND &&
        report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI) {
      count += csi_wideband_cri_ri_pmi_cqi_pack(&report_cfg[i], &report_value[i], &o_csi1[count]);
    } else if (report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_NONE) {
      count += csi_none_pack(&report_cfg[i], &report_value[i], &o_csi1[count]);
    } else {
      ERROR("CSI frequency (%d) and quantity (%d) combination is not implemented",
            report_cfg[i].cfg.freq_cfg,
            report_cfg[i].cfg.quantity);
    }
  }

  return (int)count;
}

int srsran_csi_part1_unpack(const srsran_csi_report_cfg_t* report_cfg,
                            uint32_t                       nof_reports,
                            uint8_t*                       o_csi1,
                            uint32_t                       max_o_csi1,
                            srsran_csi_report_value_t*     report_value)
{
  uint32_t count = 0;

  if (report_cfg == NULL || report_value == NULL || o_csi1 == NULL) {
    return SRSRAN_ERROR_INVALID_INPUTS;
  }

  int n = srsran_csi_part1_nof_bits(report_cfg, nof_reports);
  if (n > (int)max_o_csi1) {
    ERROR("The maximum number of CSI bits (%d) is not enough to accommodate %d bits", max_o_csi1, n);
    return SRSRAN_ERROR;
  }

  for (uint32_t i = 0; i < nof_reports && count < max_o_csi1; i++) {
    if (report_cfg[i].cfg.freq_cfg == SRSRAN_CSI_REPORT_FREQ_WIDEBAND &&
        report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI) {
      count += csi_wideband_cri_ri_pmi_cqi_unpack(&report_cfg[i], &o_csi1[count], &report_value[i]);
    } else if (report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_NONE) {
      count += csi_none_unpack(&report_cfg[i], &o_csi1[count], &report_value[i]);
    } else {
      ERROR("CSI frequency (%d) and quantity (%d) combination is not implemented",
            report_cfg[i].cfg.freq_cfg,
            report_cfg[i].cfg.quantity);
    }
  }

  return (int)count;
}

uint32_t srsran_csi_str(const srsran_csi_report_cfg_t*   report_cfg,
                        const srsran_csi_report_value_t* report_value,
                        uint32_t                         nof_reports,
                        char*                            str,
                        uint32_t                         str_len)
{
  uint32_t len = 0;
  for (uint32_t i = 0; i < nof_reports; i++) {
    if (report_cfg[i].cfg.freq_cfg == SRSRAN_CSI_REPORT_FREQ_WIDEBAND &&
        report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI) {
      len = srsran_print_check(str, str_len, len, "cqi=%d ", report_value[i].wideband_cri_ri_pmi_cqi.cqi);
    } else if (report_cfg[i].cfg.quantity == SRSRAN_CSI_REPORT_QUANTITY_NONE) {
      char tmp[20] = {};
      srsran_vec_sprint_bin(tmp, sizeof(tmp), report_value[i].none, report_cfg->K_csi_rs);
      len = srsran_print_check(str, str_len, len, "csi=%s ", tmp);
    }
  }
  return len;
}
