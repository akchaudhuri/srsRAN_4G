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

#ifndef SRSRAN_CSI_NR_H
#define SRSRAN_CSI_NR_H

#include "uci_cfg_nr.h"

/**
 * @brief Processes a new NZP-CSI-RS channel measurement, it maps the given measurement into the current measurements
 * applying an exponential moving average filter
 * @param csi_resources CSI Resource configuration, links NZP-CSI-RS resources with CSI Measurements
 * @param measurements Current CSI measurements
 * @param new_measure New NZP-CSI-RS channel measurement
 * @param nzp_csi_rs_id NZP-CSI-RS resource set identifier
 * @return SRSRAN_SUCCESS if the provided information is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int
srsran_csi_new_nzp_csi_rs_measurement(const srsran_csi_hl_resource_cfg_t csi_resources[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                      srsran_csi_channel_measurements_t  measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                      const srsran_csi_channel_measurements_t* new_measure,
                                      uint32_t                                 nzp_csi_rs_id);

/**
 * @brief Processes a new CSI-IM measurement (EPRE on the CSI-IM resource elements). It maps the measurement into every
 * CSI resource setting of type CSI-IM that contains the given CSI-IM resource set, with an exponential moving average.
 * @param csi_resources CSI Resource configuration, indexed by csi-ResourceConfigId
 * @param measurements Current CSI measurements, indexed by csi-ResourceConfigId
 * @param new_measure New CSI-IM measurement (only wideband_epre_dBm and K_csi_rs are used)
 * @param csi_im_set_id CSI-IM resource set identifier
 * @return SRSRAN_SUCCESS if the provided information is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int
srsran_csi_new_csi_im_measurement(const srsran_csi_hl_resource_cfg_t csi_resources[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                  srsran_csi_channel_measurements_t  measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                  const srsran_csi_channel_measurements_t* new_measure,
                                  uint32_t                                 csi_im_set_id);

/**
 * @brief SINR threshold for a CQI entry: the per-resource-element SINR (dB) at which the transport format of the
 * entry reaches 10 % first-transmission BLER in AWGN.
 *
 * TS 38.214 defines modulation and code rate per CQI but no SNR thresholds. The thresholds here are the Shannon SNR of
 * the entry's spectral efficiency plus an implementation loss measured on the Advaya testbed (srsUE with ZMQ, AWGN,
 * per-RE SINR, 10 % first-transmission BLER) for the 64QAM-table MCS 6, 8, 10, 16, 18, 22, 24, 26 and 28 (SE 0.8770,
 * 1.1758, 1.3281, 2.5703, 2.7305, 3.9023, 4.5234, 5.1152, 5.5547; loss 2.54, 2.09, 3.09, 2.36, 3.03, 2.80, 3.69, 4.23,
 * 5.42 dB). The loss grows with the code rate, and steps up where the modulation changes at low rate: QPSK (MCS 8) to
 * 16QAM (MCS 10), and 16QAM (MCS 16) to 64QAM (MCS 18). It is interpolated linearly in SE between measured points and
 * held at the end values outside them, so entries other than those SEs (table 1: CQI 5, 6, 10 and 12-15 are measured)
 * are interpolations or extrapolations.
 * @param table CQI table
 * @param cqi CQI index (1..15)
 * @return The threshold in dB, NAN if the inputs are invalid
 */
SRSRAN_API float srsran_csi_cqi_snr_threshold_db(srsran_csi_cqi_table_t table, uint32_t cqi);

/**
 * @brief Maps a per-resource-element SINR to the highest CQI whose threshold it reaches
 * @param table CQI table
 * @param sinr_db SINR in dB
 * @return CQI index 1..15, or 0 (out of range) if the SINR is below the CQI 1 threshold or not a number
 */
SRSRAN_API uint32_t srsran_csi_sinr_to_cqi(srsran_csi_cqi_table_t table, float sinr_db);

/**
 * @brief Generates CSI report configuration from the higher layer configuration for a given slot
 * @param cfg Higher layer report configuration
 * @param slot_cfg Current slot configuration
 * @param[out] report_cfg Report configuration for the given slot
 * @return The number CSI reports for transmission if the provided data is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int srsran_csi_reports_generate(const srsran_csi_hl_cfg_t* cfg,
                                           const srsran_slot_cfg_t*   slot_cfg,
                                           srsran_csi_report_cfg_t    report_cfg[SRSRAN_CSI_SLOT_MAX_NOF_REPORT]);

/**
 * @brief Quantifies a given set of CSI reports from the given set of measurements
 * @param reports Set of report configuration
 * @param measurements Set of measurements to quantify
 * @param report_value Set of report values
 * @return The number CSI reports for transmission if the provided data is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int
srsran_csi_reports_quantify(const srsran_csi_report_cfg_t           reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                            const srsran_csi_channel_measurements_t measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                            srsran_csi_report_value_t               report_value[SRSRAN_CSI_SLOT_MAX_NOF_REPORT]);

/**
 * @brief Quantifies a given set of CSI reports from the given set of measurements, with CQI parameters
 *
 * For each wideband CRI/RI/PMI/CQI report:
 * - if the channel measurement exists and the report's CSI-IM measurement exists, SINR = channel RSRP - CSI-IM EPRE;
 * - if only the channel measurement exists, SINR = the channel measurement's own SNR estimate;
 * - if no channel measurement exists yet, SINR = SSB SNR - first_report_margin_db;
 * - if there is no SSB SNR either, CQI 1 is reported.
 * The CQI is srsran_csi_sinr_to_cqi(SINR + snr_to_cqi_offset_db), limited to cqi_max.
 * @param reports Set of report configuration
 * @param measurements Set of measurements to quantify, indexed by csi-ResourceConfigId
 * @param cfg CQI parameters, NULL for defaults (no offset, 3 dB margin, CQI max 15, no SSB SNR)
 * @param report_value Set of report values
 * @param info Optional (may be NULL) per-report information for logging
 * @return The number CSI reports for transmission if the provided data is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int
srsran_csi_reports_quantify_cfg(const srsran_csi_report_cfg_t           reports[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                                const srsran_csi_channel_measurements_t measurements[SRSRAN_CSI_MAX_NOF_RESOURCES],
                                const srsran_csi_quantify_cfg_t*        cfg,
                                srsran_csi_report_value_t               report_value[SRSRAN_CSI_SLOT_MAX_NOF_REPORT],
                                srsran_csi_quantify_info_t              info[SRSRAN_CSI_SLOT_MAX_NOF_REPORT]);

/**
 * @brief Compute number of CSI bits necessary to transmit all the CSI reports for a PUCCH transmission
 * @param report_list Provides the CSI report list
 * @param nof_reports Number of CSI reports in the list
 * @return The number of bits if the provided list is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int srsran_csi_part1_nof_bits(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports);

/**
 * @brief Compute number of CSI bits necessary to transmit all the CSI part 2 reports for a PUCCH transmission
 * @param report_list Provides the CSI report list
 * @param nof_reports Number of CSI reports in the list
 * @return The number of bits if the provided list is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int srsran_csi_part2_nof_bits(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports);

/**
 * @brief Checks if the report list contains part 2 CSI report
 * @param report_list Report list
 * @param nof_reports Number of reports in the list
 * @return True if at least one report contains part 2, false otherwise
 */
SRSRAN_API bool srsran_csi_has_part2(const srsran_csi_report_cfg_t* report_list, uint32_t nof_reports);

/**
 * @brief Pack CSI part 1 bits for a PUCCH or PUSCH transmission
 * @param report_list Provides the CSI report list
 * @param nof_reports Number of CSI reports in the list
 * @param o_csi1 CSI bits
 * @param max_o_csi1 Maximum number of CSI bits
 * @return number of packed bits if provided data is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int srsran_csi_part1_pack(const srsran_csi_report_cfg_t*   report_cfg,
                                     const srsran_csi_report_value_t* report_value,
                                     uint32_t                         nof_reports,
                                     uint8_t*                         o_csi1,
                                     uint32_t                         max_o_csi1);

/**
 *@brief Unpacks CSI part 1 bits for PUCCH or PUSCH transmission
 * @param report_list Provides the CSI report list
 * @param nof_reports Number of CSI reports in the list
 * @param o_csi1 CSI bits
 * @param max_o_csi1 Maximum number of CSI bits
 * @param report_value
 * @return SRSRAN_SUCCESS if provided data is valid, SRSRAN_ERROR code otherwise
 */
SRSRAN_API int srsran_csi_part1_unpack(const srsran_csi_report_cfg_t* report_cfg,
                                       uint32_t                       nof_reports,
                                       uint8_t*                       o_csi1,
                                       uint32_t                       max_o_csi1,
                                       srsran_csi_report_value_t*     report_value);

/**
 * @brief Converts to string a given list of CSI reports
 * @param report_cfg Report configuration list
 * @param report_value Report value list
 * @param nof_reports Number of reports
 * @param str String pointer
 * @param str_len Maximum string length
 * @return Number of used characters
 */
SRSRAN_API uint32_t srsran_csi_str(const srsran_csi_report_cfg_t*   report_cfg,
                                   const srsran_csi_report_value_t* report_value,
                                   uint32_t                         nof_reports,
                                   char*                            str,
                                   uint32_t                         str_len);

#endif // SRSRAN_CSI_NR_H
