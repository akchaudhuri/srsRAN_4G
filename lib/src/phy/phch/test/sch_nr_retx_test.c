/**
 * Copyright 2013-2023 Software Radio Systems Limited
 * Copyright 2026 Advaya (SCH NR retransmission test)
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
 * Retransmission of a multi-code-block transport block whose first code block passed its CRC on the first attempt.
 *
 * Attempt 0: the LLRs of CB 0 are clean; every later CB gets weak random LLRs (+-1, no information), so CB 0
 * decodes and the TB does not. Random rather than 0: a CB of all-zero LLRs can decode to the all-zero word, whose
 * CRC matches. Attempt 1: the same rv, all LLRs clean, the soft buffer kept (a HARQ retransmission). The decoder skips CB 0
 * because its CRC already matched; it must still step over CB 0's E soft bits, or CB 1 onwards are rate-dematched
 * from the wrong part of the input and the TB never decodes.
 */

#include "srsran/phy/phch/ra_nr.h"
#include "srsran/phy/phch/sch_nr.h"
#include "srsran/phy/utils/debug.h"
#include "srsran/phy/utils/random.h"
#include "srsran/phy/utils/vector.h"
#include <getopt.h>
#include <string.h>

static srsran_carrier_nr_t carrier   = SRSRAN_DEFAULT_CARRIER_NR;
static uint32_t            n_prb     = 52;
static uint32_t            mcs       = 24;
static uint32_t            rv        = 0;
static srsran_sch_cfg_nr_t pdsch_cfg = {};

static void usage(char* prog)
{
  printf("Usage: %s [Ppmr]\n", prog);
  printf("\t-P Number of carrier PRB [Default %d]\n", carrier.nof_prb);
  printf("\t-p Number of grant PRB [Default %d]\n", n_prb);
  printf("\t-m MCS (64QAM table) [Default %d]\n", mcs);
  printf("\t-r Redundancy version of both attempts [Default %d]\n", rv);
}

static int parse_args(int argc, char** argv)
{
  int opt;
  while ((opt = getopt(argc, argv, "Ppmr")) != -1) {
    switch (opt) {
      case 'P':
        carrier.nof_prb = (uint32_t)strtol(argv[optind], NULL, 10);
        break;
      case 'p':
        n_prb = (uint32_t)strtol(argv[optind], NULL, 10);
        break;
      case 'm':
        mcs = (uint32_t)strtol(argv[optind], NULL, 10);
        break;
      case 'r':
        rv = (uint32_t)strtol(argv[optind], NULL, 10);
        break;
      default:
        usage(argv[0]);
        return SRSRAN_ERROR;
    }
  }
  return SRSRAN_SUCCESS;
}

// Rate-matching output length of the first transmitted CB: TS 38.212 5.4.2.1 (sch_nr.c sch_nr_get_E) for j = 0,
// where j <= Cp - mod(G / (Nl Qm), Cp) - 1 always holds, so E = Nl Qm floor(G / (Nl Qm Cp))
static uint32_t first_cb_E(const srsran_sch_nr_tb_info_t* cfg)
{
  uint32_t nlqm = cfg->Nl * cfg->Qm;
  return nlqm * (cfg->G / (nlqm * cfg->Cp));
}

int main(int argc, char** argv)
{
  int                    ret           = SRSRAN_ERROR;
  srsran_sch_nr_t        sch_nr_tx     = {};
  srsran_sch_nr_t        sch_nr_rx     = {};
  srsran_softbuffer_tx_t softbuffer_tx = {};
  srsran_softbuffer_rx_t softbuffer_rx = {};
  srsran_random_t        rand_gen      = srsran_random_init(1234);
  uint8_t*               data_tx       = srsran_vec_u8_malloc(1024 * 1024);
  uint8_t*               encoded       = srsran_vec_u8_malloc(1024 * 1024 * 8);
  int8_t*                llr           = srsran_vec_i8_malloc(1024 * 1024 * 8);
  uint8_t*               data_rx       = srsran_vec_u8_malloc(1024 * 1024);

  pdsch_cfg.sch_cfg.mcs_table = srsran_mcs_table_64qam;
  if (parse_args(argc, argv) < SRSRAN_SUCCESS) {
    goto clean_exit;
  }
  if (data_tx == NULL || encoded == NULL || llr == NULL || data_rx == NULL) {
    goto clean_exit;
  }

  srsran_sch_nr_args_t args   = {};
  args.disable_simd           = false;
  args.decoder_use_flooded    = false;
  args.decoder_scaling_factor = 0.8;
  args.max_nof_iter           = 10;
  if (srsran_sch_nr_init_tx(&sch_nr_tx, &args) < SRSRAN_SUCCESS ||
      srsran_sch_nr_init_rx(&sch_nr_rx, &args) < SRSRAN_SUCCESS) {
    ERROR("Error initiating SCH NR");
    goto clean_exit;
  }
  if (srsran_sch_nr_set_carrier(&sch_nr_tx, &carrier) < SRSRAN_SUCCESS ||
      srsran_sch_nr_set_carrier(&sch_nr_rx, &carrier) < SRSRAN_SUCCESS) {
    ERROR("Error setting SCH NR carrier");
    goto clean_exit;
  }
  if (srsran_softbuffer_tx_init_guru(&softbuffer_tx, SRSRAN_SCH_NR_MAX_NOF_CB_LDPC, SRSRAN_LDPC_MAX_LEN_ENCODED_CB) <
          SRSRAN_SUCCESS ||
      srsran_softbuffer_rx_init_guru(&softbuffer_rx, SRSRAN_SCH_NR_MAX_NOF_CB_LDPC, SRSRAN_LDPC_MAX_LEN_ENCODED_CB) <
          SRSRAN_SUCCESS) {
    ERROR("Error init soft-buffer");
    goto clean_exit;
  }

  // Grant as in sch_nr_test: symbols 1-13, DCI 1_0, n_prb PRB
  pdsch_cfg.grant.S                                = 1;
  pdsch_cfg.grant.L                                = 13;
  pdsch_cfg.grant.k                                = 0;
  pdsch_cfg.grant.nof_layers                       = carrier.max_mimo_layers;
  pdsch_cfg.grant.dci_format                       = srsran_dci_format_nr_1_0;
  pdsch_cfg.grant.nof_dmrs_cdm_groups_without_data = 1;
  for (uint32_t n = 0; n < SRSRAN_MAX_PRB_NR; n++) {
    pdsch_cfg.grant.prb_idx[n] = (n < n_prb);
  }

  srsran_sch_tb_t tb = {};
  tb.rv              = rv;
  if (srsran_ra_nr_fill_tb(&pdsch_cfg, &pdsch_cfg.grant, mcs, &tb) < SRSRAN_SUCCESS) {
    ERROR("Error filling tb");
    goto clean_exit;
  }

  srsran_sch_nr_tb_info_t cfg = {};
  if (srsran_sch_nr_fill_tb_info(&carrier, &pdsch_cfg.sch_cfg, &tb, &cfg) < SRSRAN_SUCCESS) {
    ERROR("Error filling tb info");
    goto clean_exit;
  }
  if (cfg.C < 2) {
    ERROR("The test needs at least 2 code blocks; n_prb=%d mcs=%d gives C=%d", n_prb, mcs, cfg.C);
    goto clean_exit;
  }
  uint32_t E0 = first_cb_E(&cfg);

  for (uint32_t i = 0; i < tb.tbs / 8; i++) {
    data_tx[i] = (uint8_t)srsran_random_uniform_int_dist(rand_gen, 0, UINT8_MAX);
  }
  tb.softbuffer.tx = &softbuffer_tx;
  if (srsran_dlsch_nr_encode(&sch_nr_tx, &pdsch_cfg.sch_cfg, &tb, data_tx, encoded) < SRSRAN_SUCCESS) {
    ERROR("Error encoding");
    goto clean_exit;
  }

  // Attempt 0: CB 0 clean, the rest weak random LLRs
  for (uint32_t i = 0; i < tb.nof_bits; i++) {
    llr[i] = (i < E0) ? (encoded[i] ? -10 : +10) : (srsran_random_bool(rand_gen, 0.5f) ? -1 : +1);
  }
  tb.softbuffer.rx = &softbuffer_rx;
  srsran_softbuffer_rx_reset_tbs(&softbuffer_rx, tb.tbs);
  srsran_sch_tb_res_nr_t res = {};
  res.payload                = data_rx;
  if (srsran_dlsch_nr_decode(&sch_nr_rx, &pdsch_cfg.sch_cfg, &tb, llr, &res) < SRSRAN_SUCCESS) {
    ERROR("Error decoding attempt 0");
    goto clean_exit;
  }
  if (res.crc || !softbuffer_rx.cb_crc[0] || softbuffer_rx.cb_crc[1]) {
    ERROR("Attempt 0 should decode CB 0 only: TB CRC=%s CB0=%s CB1=%s",
          res.crc ? "OK" : "KO",
          softbuffer_rx.cb_crc[0] ? "OK" : "KO",
          softbuffer_rx.cb_crc[1] ? "OK" : "KO");
    goto clean_exit;
  }

  // Attempt 1: same rv, all clean, soft buffer kept
  for (uint32_t i = 0; i < tb.nof_bits; i++) {
    llr[i] = encoded[i] ? -10 : +10;
  }
  memset(data_rx, 0, tb.tbs / 8);
  res         = (srsran_sch_tb_res_nr_t){};
  res.payload = data_rx;
  if (srsran_dlsch_nr_decode(&sch_nr_rx, &pdsch_cfg.sch_cfg, &tb, llr, &res) < SRSRAN_SUCCESS) {
    ERROR("Error decoding attempt 1");
    goto clean_exit;
  }
  if (!res.crc) {
    ERROR("Retransmission failed: n_prb=%d mcs=%d rv=%d TBS=%d C=%d E0=%d", n_prb, mcs, rv, tb.tbs, cfg.C, E0);
    goto clean_exit;
  }
  if (memcmp(data_tx, data_rx, tb.tbs / 8) != 0) {
    ERROR("Retransmission: Tx/Rx data differ: n_prb=%d mcs=%d TBS=%d", n_prb, mcs, tb.tbs);
    goto clean_exit;
  }

  printf("n_prb=%d mcs=%d rv=%d TBS=%d C=%d: PASSED\n", n_prb, mcs, rv, tb.tbs, cfg.C);
  ret = SRSRAN_SUCCESS;

clean_exit:
  srsran_random_free(rand_gen);
  srsran_sch_nr_free(&sch_nr_tx);
  srsran_sch_nr_free(&sch_nr_rx);
  free(data_tx);
  free(data_rx);
  free(llr);
  free(encoded);
  srsran_softbuffer_tx_free(&softbuffer_tx);
  srsran_softbuffer_rx_free(&softbuffer_rx);
  return ret;
}
