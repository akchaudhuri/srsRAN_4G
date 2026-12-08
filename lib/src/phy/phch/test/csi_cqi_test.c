/**
 * Copyright 2013-2023 Software Radio Systems Limited
 * Copyright 2026 Advaya (CQI reporting tests, issue #10)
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

/*
 * Tests for NR CQI reporting: SINR->CQI thresholds, CSI resource binding, CSI-IM interference measurement and
 * fallback, and the first report from the SSB SNR.
 */

#include "srsran/phy/ch_estimation/csi_rs.h"
#include "srsran/phy/phch/csi.h"
#include "srsran/phy/utils/vector.h"
#include "srsran/support/srsran_test.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef TESTASSERT_EQ
#define TESTASSERT_EQ(EXPECTED, ACTUAL) TESTASSERT((long)(EXPECTED) == (long)(ACTUAL))
#endif
#define NEAR(A, B, TOL) (fabsf((float)(A) - (float)(B)) <= (TOL))

static float shannon_db(float se)
{
  return 10.0f * log10f(powf(2.0f, se) - 1.0f);
}

static int test_thresholds(void)
{
  // Measured points: CQI 12..15 of table 1 have the SE of MCS 22, 24, 26, 28 (64QAM table)
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 12), 14.25f, 0.02f));
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 13), 17.11f, 0.02f));
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 14), 19.50f, 0.02f));
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 15), 22.05f, 0.02f));

  // Measured points: CQI 5 and 6 of table 1 have the SE of MCS 6 and 8 (QPSK): 1.76 and 3.09 dB
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 5), 1.76f, 0.02f));
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 6), 3.09f, 0.02f));

  // Below SE 0.8770 (MCS 6) the loss is held at 2.54 dB (CQI 1-4, extrapolated)
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 1), shannon_db(0.1523f) + 2.54f, 0.01f));
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 4), shannon_db(0.6016f) + 2.54f, 0.01f));

  // CQI 7-9 (16QAM) interpolate between MCS 10 (SE 1.3281, 3.09 dB) and MCS 16 (SE 2.5703, 2.36 dB)
  float loss9 = 3.09f + (2.4063f - 1.3281f) * (2.36f - 3.09f) / (2.5703f - 1.3281f);
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 9), shannon_db(2.4063f) + loss9, 0.01f));

  // CQI 10 (SE 2.7305) is the measured MCS 18 point: 10.54 dB
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 10), 10.54f, 0.02f));

  // Between measured points the loss is linear in SE: CQI 11 (SE 3.3223) between MCS 18 and 22
  float loss11 = 3.03f + (3.3223f - 2.7305f) * (2.80f - 3.03f) / (3.9023f - 2.7305f);
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 11), shannon_db(3.3223f) + loss11, 0.01f));

  // Above SE 5.5547 the loss is held at 5.42 dB (table 2, CQI 15, SE 7.4063: extrapolated)
  TESTASSERT(NEAR(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_2, 15), shannon_db(7.4063f) + 5.42f, 0.01f));

  // The measured MCS 16 point (SE 2.5703, 9.30 dB) lies between CQI 9 and CQI 10
  TESTASSERT(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 9) < 9.30f);
  TESTASSERT(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 10) > 9.30f);

  // Invalid inputs
  TESTASSERT(isnan(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 0)));
  TESTASSERT(isnan(srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, 16)));
  TESTASSERT(isnan(srsran_csi_cqi_snr_threshold_db((srsran_csi_cqi_table_t)3, 1)));

  // Strictly increasing in every table
  for (uint32_t t = 0; t < 3; t++) {
    for (uint32_t cqi = 2; cqi <= 15; cqi++) {
      TESTASSERT(srsran_csi_cqi_snr_threshold_db(t, cqi) > srsran_csi_cqi_snr_threshold_db(t, cqi - 1));
    }
  }
  return SRSRAN_SUCCESS;
}

static int test_mapping(void)
{
  for (uint32_t t = 0; t < 3; t++) {
    // Table edges
    TESTASSERT_EQ(0, srsran_csi_sinr_to_cqi(t, -30.0f));
    TESTASSERT_EQ(15, srsran_csi_sinr_to_cqi(t, 60.0f));
    TESTASSERT_EQ(0, srsran_csi_sinr_to_cqi(t, NAN));

    // Exactly at each threshold gives that CQI, just below gives the one before
    for (uint32_t cqi = 1; cqi <= 15; cqi++) {
      float th = srsran_csi_cqi_snr_threshold_db(t, cqi);
      TESTASSERT_EQ(cqi, srsran_csi_sinr_to_cqi(t, th));
      TESTASSERT_EQ(cqi - 1, srsran_csi_sinr_to_cqi(t, th - 0.01f));
    }

    // Monotonic non-decreasing over a fine sweep
    uint32_t prev = 0;
    for (float snr = -20.0f; snr <= 40.0f; snr += 0.05f) {
      uint32_t cqi = srsran_csi_sinr_to_cqi(t, snr);
      TESTASSERT(cqi >= prev);
      TESTASSERT(cqi <= 15);
      prev = cqi;
    }
  }
  TESTASSERT_EQ(0, srsran_csi_sinr_to_cqi((srsran_csi_cqi_table_t)3, 10.0f));
  return SRSRAN_SUCCESS;
}

// The testbed's gNB configuration: ResourceConfig 0 -> NZP set 0, 1 -> CSI-IM set 0, 2 -> NZP set 1 (TRS)
static void make_resources(srsran_csi_hl_resource_cfg_t res[SRSRAN_CSI_MAX_NOF_RESOURCES])
{
  memset(res, 0, sizeof(srsran_csi_hl_resource_cfg_t) * SRSRAN_CSI_MAX_NOF_RESOURCES);
  res[0].type                                                 = SRSRAN_CSI_HL_RESOURCE_CFG_TYPE_NZP_CSI_RS_SSB;
  res[0].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list[0]    = 0;
  res[0].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list_count = 1;
  res[1].type                                                 = SRSRAN_CSI_HL_RESOURCE_CFG_TYPE_IM;
  res[1].csi_im.resource_set_id_list[0]                       = 0;
  res[1].csi_im.resource_set_id_list_count                    = 1;
  res[2].type                                                 = SRSRAN_CSI_HL_RESOURCE_CFG_TYPE_NZP_CSI_RS_SSB;
  res[2].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list[0]    = 1;
  res[2].nzp_csi_rs_ssb.nzp_csi_rs_resource_set_id_list_count = 1;
}

static void make_report(srsran_csi_report_cfg_t reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT], bool with_im)
{
  memset(reports, 0, sizeof(srsran_csi_report_cfg_t) * SRSRAN_CSI_SLOT_MAX_NOF_REPORT);
  reports[0].cfg.type                = SRSRAN_CSI_REPORT_TYPE_PERIODIC;
  reports[0].cfg.channel_meas_id     = 0;
  reports[0].cfg.interf_meas_present = with_im;
  reports[0].cfg.interf_meas_id      = 1;
  reports[0].cfg.quantity            = SRSRAN_CSI_REPORT_QUANTITY_CRI_RI_PMI_CQI;
  reports[0].cfg.freq_cfg            = SRSRAN_CSI_REPORT_FREQ_WIDEBAND;
  reports[0].cfg.cqi_table           = SRSRAN_CSI_CQI_TABLE_1;
  reports[0].nof_ports               = 1;
  reports[0].K_csi_rs                = 1;
}

static int quantify(const srsran_csi_report_cfg_t*           reports,
                    const srsran_csi_channel_measurements_t* meas,
                    const srsran_csi_quantify_cfg_t*         q,
                    srsran_csi_quantify_info_t*              info)
{
  srsran_csi_report_value_t values[SRSRAN_CSI_SLOT_MAX_NOF_REPORT] = {};
  int                       n = srsran_csi_reports_quantify_cfg(reports, meas, q, values, info);
  TESTASSERT_EQ(1, n);
  TESTASSERT_EQ(info[0].cqi, values[0].wideband_cri_ri_pmi_cqi.cqi);
  return SRSRAN_SUCCESS;
}

static int test_binding_and_sources(void)
{
  srsran_csi_hl_resource_cfg_t      res[SRSRAN_CSI_MAX_NOF_RESOURCES];
  srsran_csi_channel_measurements_t meas[SRSRAN_CSI_MAX_NOF_RESOURCES] = {};
  srsran_csi_report_cfg_t           reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT];
  srsran_csi_quantify_info_t        info[SRSRAN_CSI_SLOT_MAX_NOF_REPORT] = {};
  srsran_csi_quantify_cfg_t         q = {.snr_to_cqi_offset_db = 0, .first_report_margin_db = 3, .cqi_max = 15};
  make_resources(res);
  make_report(reports, true);

  // 1. No measurement, no SSB SNR: CQI 1
  q.ssb_snr_db = NAN;
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_NONE, info[0].source);
  TESTASSERT_EQ(1, info[0].cqi);

  // 2. First report from SSB SNR minus margin
  q.ssb_snr_db = 15.0f;
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_SSB, info[0].source);
  TESTASSERT(NEAR(info[0].sinr_db, 12.0f, 1e-4f));
  TESTASSERT_EQ(srsran_csi_sinr_to_cqi(SRSRAN_CSI_CQI_TABLE_1, 12.0f), info[0].cqi);

  // 3. NZP-CSI-RS set 1 (TRS) must not land in ResourceConfig 0
  srsran_csi_channel_measurements_t m = {};
  m.wideband_rsrp_dBm                 = -20.0f;
  m.wideband_epre_dBm                 = -19.0f;
  m.wideband_snr_db                   = 5.0f;
  m.K_csi_rs                          = 4;
  m.nof_ports                         = 1;
  TESTASSERT_EQ(SRSRAN_SUCCESS, srsran_csi_new_nzp_csi_rs_measurement(res, meas, &m, 1));
  TESTASSERT_EQ(0, meas[0].K_csi_rs);
  TESTASSERT_EQ(4, meas[2].K_csi_rs);
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_SSB, info[0].source);

  // 4. NZP-CSI-RS set 0 measured, no CSI-IM yet: fall back to the NZP SNR estimate
  m.wideband_rsrp_dBm = -10.0f;
  m.wideband_epre_dBm = -9.5f;
  m.wideband_snr_db   = 18.0f;
  m.K_csi_rs          = 1;
  TESTASSERT_EQ(SRSRAN_SUCCESS, srsran_csi_new_nzp_csi_rs_measurement(res, meas, &m, 0));
  TESTASSERT(NEAR(meas[2].wideband_snr_db, 5.0f, 1e-4f)); // set 0 must not be averaged into ResourceConfig 2
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_NZP, info[0].source);
  TESTASSERT(NEAR(info[0].sinr_db, 18.0f, 1e-4f));
  TESTASSERT_EQ(srsran_csi_sinr_to_cqi(SRSRAN_CSI_CQI_TABLE_1, 18.0f), info[0].cqi);

  // 5. CSI-IM set 0 measured: SINR = RSRP - CSI-IM EPRE
  srsran_csi_channel_measurements_t im = {};
  im.wideband_epre_dBm                 = -22.0f;
  im.K_csi_rs                          = 1;
  TESTASSERT_EQ(SRSRAN_SUCCESS, srsran_csi_new_csi_im_measurement(res, meas, &im, 0));
  TESTASSERT(NEAR(meas[1].wideband_epre_dBm, -22.0f, 1e-4f));
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_IM, info[0].source);
  TESTASSERT(NEAR(info[0].sinr_db, 12.0f, 1e-4f));
  TESTASSERT_EQ(srsran_csi_sinr_to_cqi(SRSRAN_CSI_CQI_TABLE_1, 12.0f), info[0].cqi);

  // CSI-IM averaging (alpha 0.5 in dB)
  im.wideband_epre_dBm = -24.0f;
  TESTASSERT_EQ(SRSRAN_SUCCESS, srsran_csi_new_csi_im_measurement(res, meas, &im, 0));
  TESTASSERT(NEAR(meas[1].wideband_epre_dBm, -23.0f, 1e-4f));

  // A CSI-IM set not referenced by any ResourceConfig changes nothing
  im.wideband_epre_dBm = 10.0f;
  TESTASSERT_EQ(SRSRAN_SUCCESS, srsran_csi_new_csi_im_measurement(res, meas, &im, 3));
  TESTASSERT(NEAR(meas[1].wideband_epre_dBm, -23.0f, 1e-4f));

  // 6. Report without CSI-IM uses the NZP estimate even when a CSI-IM measurement exists
  make_report(reports, false);
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_NZP, info[0].source);
  make_report(reports, true);

  // 7. Offset is applied before mapping; info keeps the SINR before the offset
  q.snr_to_cqi_offset_db = 0.66f;
  float sinr             = -10.0f - (-23.0f); // 13 dB
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT(NEAR(info[0].sinr_db, sinr, 1e-4f));
  TESTASSERT_EQ(srsran_csi_sinr_to_cqi(SRSRAN_CSI_CQI_TABLE_1, sinr + 0.66f), info[0].cqi);
  q.snr_to_cqi_offset_db = 0.0f;

  // 8. cqi_max limits the report
  q.cqi_max = 5;
  TESTASSERT_EQ(SRSRAN_SUCCESS, quantify(reports, meas, &q, info));
  TESTASSERT_EQ(5, info[0].cqi);
  q.cqi_max = 15;

  // 9. Two reports: the second is quantified too (the report loop used to stop on report 0's type only)
  srsran_csi_report_value_t values[SRSRAN_CSI_SLOT_MAX_NOF_REPORT] = {};
  reports[1]                                                       = reports[0];
  reports[1].cfg.interf_meas_present                               = false;
  TESTASSERT_EQ(2, srsran_csi_reports_quantify_cfg(reports, meas, &q, values, info));
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_IM, info[0].source);
  TESTASSERT_EQ(SRSRAN_CSI_SINR_SOURCE_NZP, info[1].source);

  // 10. Legacy entry point uses defaults and maps from measurements
  TESTASSERT_EQ(2, srsran_csi_reports_quantify(reports, meas, values));
  TESTASSERT_EQ(srsran_csi_sinr_to_cqi(SRSRAN_CSI_CQI_TABLE_1, sinr), values[0].wideband_cri_ri_pmi_cqi.cqi);

  return SRSRAN_SUCCESS;
}

static int test_csi_im_measure(void)
{
  srsran_carrier_nr_t carrier = {};
  carrier.nof_prb             = 52;
  carrier.start               = 0;
  uint32_t nof_re             = SRSRAN_NRE * carrier.nof_prb * SRSRAN_NSYMB_PER_SLOT_NR;
  cf_t*    grid               = srsran_vec_cf_malloc(nof_re);
  TESTASSERT(grid != NULL);

  // Signal of power 1 everywhere, power 0.01 (-20 dB) on the pattern-1 CSI-IM REs (k = 8..11, l = 13)
  for (uint32_t i = 0; i < nof_re; i++) {
    grid[i] = 1.0f;
  }
  for (uint32_t n = 0; n < carrier.nof_prb; n++) {
    for (uint32_t k = 8; k < 12; k++) {
      grid[13 * SRSRAN_NRE * carrier.nof_prb + n * SRSRAN_NRE + k] = 0.1f;
    }
  }

  srsran_csi_im_set_t set           = {};
  set.count                         = 1;
  set.data[0].id                    = 0;
  set.data[0].pattern               = 1;
  set.data[0].subcarrier_location   = 8;
  set.data[0].symbol_location       = 13;
  set.data[0].freq_band.start_rb    = 0;
  set.data[0].freq_band.nof_rb      = 52;
  set.data[0].periodicity.period    = 20;
  set.data[0].periodicity.offset    = 2;
  srsran_slot_cfg_t                 slot = {.idx = 22};
  srsran_csi_channel_measurements_t m    = {};

  TESTASSERT_EQ(1, srsran_csi_im_measure(&carrier, &slot, &set, grid, &m));
  TESTASSERT(NEAR(m.wideband_epre_dBm, -20.0f, 0.01f));
  TESTASSERT_EQ(1, m.K_csi_rs);

  // Not scheduled in this slot
  slot.idx = 23;
  TESTASSERT_EQ(0, srsran_csi_im_measure(&carrier, &slot, &set, grid, &m));

  // Pattern 0: k = 2, 3 in l = 4, 5
  for (uint32_t n = 0; n < carrier.nof_prb; n++) {
    for (uint32_t l = 4; l < 6; l++) {
      for (uint32_t k = 2; k < 4; k++) {
        grid[l * SRSRAN_NRE * carrier.nof_prb + n * SRSRAN_NRE + k] = 0.01f;
      }
    }
  }
  set.data[0].pattern             = 0;
  set.data[0].subcarrier_location = 2;
  set.data[0].symbol_location     = 4;
  slot.idx                        = 2;
  TESTASSERT_EQ(1, srsran_csi_im_measure(&carrier, &slot, &set, grid, &m));
  TESTASSERT(NEAR(m.wideband_epre_dBm, -40.0f, 0.01f));

  // Partial band: only PRB 0..23 at -40 dB, the rest at 0 dB in the measured REs -> only PRB 0..23 measured
  set.data[0].freq_band.nof_rb = 24;
  for (uint32_t n = 24; n < carrier.nof_prb; n++) {
    for (uint32_t l = 4; l < 6; l++) {
      for (uint32_t k = 2; k < 4; k++) {
        grid[l * SRSRAN_NRE * carrier.nof_prb + n * SRSRAN_NRE + k] = 1.0f;
      }
    }
  }
  TESTASSERT_EQ(1, srsran_csi_im_measure(&carrier, &slot, &set, grid, &m));
  TESTASSERT(NEAR(m.wideband_epre_dBm, -40.0f, 0.01f));

  // Invalid location
  set.data[0].subcarrier_location = 3;
  TESTASSERT_EQ(SRSRAN_ERROR, srsran_csi_im_measure(&carrier, &slot, &set, grid, &m));

  free(grid);
  return SRSRAN_SUCCESS;
}

int main(void)
{
  if (test_thresholds() < SRSRAN_SUCCESS || test_mapping() < SRSRAN_SUCCESS ||
      test_binding_and_sources() < SRSRAN_SUCCESS || test_csi_im_measure() < SRSRAN_SUCCESS) {
    printf("Failed\n");
    return SRSRAN_ERROR;
  }
  for (uint32_t cqi = 1; cqi <= 15; cqi++) {
    printf("CQI %2d (table 1): %+6.2f dB\n", cqi, srsran_csi_cqi_snr_threshold_db(SRSRAN_CSI_CQI_TABLE_1, cqi));
  }
  printf("Ok\n");
  return SRSRAN_SUCCESS;
}
