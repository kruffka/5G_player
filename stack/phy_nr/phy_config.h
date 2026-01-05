#ifndef _PHY_CONFIG_H_
#define _PHY_CONFIG_H_

#include <stdint.h>
#include <stdbool.h>

typedef struct phy_config_t {
    uint32_t id;
    uint64_t downlink_frequency;
    uint64_t uplink_frequency;
    int numerology;
    int nr_band;
  /// \brief Total gain of the TX chain (16-bit baseband I/Q to antenna)
  uint32_t tx_total_gain_dB;
  /// \brief Total gain of the RX chain (antenna to baseband I/Q) This is a function of rx_gain_mode (and the corresponding gain) and the rx_gain of the card.
  uint32_t rx_total_gain_dB;
    /// \brief Maximum transmit power
  int8_t tx_power_max_dBm;
    uint8_t max_ldpc_iterations;
      /// \brief Indicator that UE should perform coarse scanning around carrier
  int UE_scan_carrier;
    /// \brief Indicator that UE should enable estimation and compensation of frequency offset
  int UE_fo_compensation;
    /// IF frequency for RF
  uint64_t if_freq;
  /// UL IF frequency offset for RF
  int if_freq_off;
    // flag to activate PRB based averaging of channel estimates
  // when off, defaults to frequency domain interpolation
  int chest_freq;
  int chest_time;
    /// Flag to indicate the UE shouldn't do timing correction at all
  int no_timing_correction;
    double initial_fo; /// initial frequency offset provided by the user
  int cont_fo_comp; /// flag enabling the continuous frequency offset estimation and compensation
  /// Number of RX Antennas
  unsigned char  nb_antennas_rx;
  unsigned char  nb_antennas_tx;
  int N_RB_DL;
  int ssb_start_subcarrier;
  int ofdm_offset_divisor;
} phy_config_t;

#endif // _PHY_CONFIG_H_