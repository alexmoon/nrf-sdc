//! Front End Module support for nRF21540 in GPIO mode.
use core::marker::PhantomData;

use embassy_nrf::gpio::Pin;
#[cfg(feature = "_nrf54l")]
use embassy_nrf::pac;
use embassy_nrf::{gpiote, peripherals, Peri};

use super::fem_pin;
#[cfg(feature = "_nrf54l")]
use super::hwres;
use crate::{raw, Error, MultiprotocolServiceLayer, RetVal};

/// FEM configuration.
#[derive(Debug, Clone, Copy)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// PA activation time, in microseconds.
    pub pa_time_gap_us: u32,
    /// LNA activation time, in microseconds.
    pub lna_time_gap_us: u32,
    /// PDN settle time, in microseconds.
    pub pdn_settle_us: u32,
    /// TRX hold time, in microseconds.
    pub trx_hold_us: u32,
    /// PA gain in dB.
    pub pa_gain_db: i8,
    /// PA low and high in dB.
    pub pa_gains_db: [i8; 2],
    /// LNA gain in dB.
    pub lna_gain_db: i8,
    /// Polarity of TX_EN pin.
    pub pa_active_high: bool,
    /// Polarity of RX_EN pin.
    pub lna_active_high: bool,
    /// Polarity of PDN pin.
    pub pdn_active_high: bool,
    /// Polarity of MODE pin.
    pub mode_active_high: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            pa_time_gap_us: raw::MPSL_FEM_NRF21540_DEFAULT_PA_TIME_IN_ADVANCE_US,
            lna_time_gap_us: raw::MPSL_FEM_NRF21540_DEFAULT_LNA_TIME_IN_ADVANCE_US,
            pdn_settle_us: raw::MPSL_FEM_NRF21540_DEFAULT_PDN_SETTLE_US,
            trx_hold_us: raw::MPSL_FEM_NRF21540_DEFAULT_TRX_HOLD_US,
            pa_gain_db: raw::MPSL_FEM_NRF21540_PA_DEFAULT_GAIN_DB as i8,
            pa_gains_db: [
                raw::MPSL_FEM_NRF21540_PA_POUTA_DEFAULT_GAIN_DB as i8,
                raw::MPSL_FEM_NRF21540_PA_POUTB_DEFAULT_GAIN_DB as i8,
            ],
            lna_gain_db: raw::MPSL_FEM_NRF21540_LNA_DEFAULT_GAIN_DB as i8,
            pa_active_high: true,
            lna_active_high: true,
            pdn_active_high: true,
            mode_active_high: true,
        }
    }
}

struct PinNumbers {
    pa: raw::mpsl_fem_pin_t,
    pa_ch: u8,
    lna: raw::mpsl_fem_pin_t,
    lna_ch: u8,
    pdn: raw::mpsl_fem_pin_t,
    pdn_ch: u8,
    mode: raw::mpsl_fem_pin_t,
}

fn gpiote_pin_config(pin: raw::mpsl_fem_pin_t, ch: u8, active_high: bool) -> raw::mpsl_fem_gpiote_pin_config_t {
    raw::mpsl_fem_gpiote_pin_config_t {
        gpio_pin: pin,
        enable: true,
        active_high,
        gpiote_ch_id: ch,
        #[cfg(feature = "_nrf54l")]
        p_gpiote: pac::GPIOTE20.as_ptr() as *mut raw::NRF_GPIOTE_Type,
    }
}

fn fem_config(config: &Config) -> raw::mpsl_fem_nrf21540_config_t {
    raw::mpsl_fem_nrf21540_config_t {
        pa_time_gap_us: config.pa_time_gap_us,
        lna_time_gap_us: config.lna_time_gap_us,
        pdn_settle_us: config.pdn_settle_us,
        trx_hold_us: config.trx_hold_us,
        pa_gain_db: config.pa_gain_db,
        pa_gains_db: config.pa_gains_db,
        lna_gain_db: config.lna_gain_db,
    }
}

#[cfg(feature = "nrf52")]
mod chip {
    use super::*;

    /// Peripherals owned by the nRF21540 FEM driver.
    pub struct Peripherals<'d> {
        _ppi_ch14: Peri<'d, peripherals::PPI_CH14>,
        _ppi_ch15: Peri<'d, peripherals::PPI_CH15>,
        pub(super) pins: PinNumbers,
        _pins: PhantomData<&'d mut ()>,
    }

    impl<'d> Peripherals<'d> {
        /// Create a new instance of the peripherals for FEM.
        #[allow(clippy::too_many_arguments)]
        pub fn new(
            ppi_ch14: Peri<'d, peripherals::PPI_CH14>,
            ppi_ch15: Peri<'d, peripherals::PPI_CH15>,
            pa: Peri<'d, impl Pin>,
            pa_ch: Peri<'d, impl gpiote::Channel>,
            lna: Peri<'d, impl Pin>,
            lna_ch: Peri<'d, impl gpiote::Channel>,
            pdn: Peri<'d, impl Pin>,
            pdn_ch: Peri<'d, impl gpiote::Channel>,
            mode: Peri<'d, impl Pin>,
        ) -> Self {
            Self {
                _ppi_ch14: ppi_ch14,
                _ppi_ch15: ppi_ch15,
                pins: PinNumbers {
                    pa: fem_pin(&*pa),
                    pa_ch: pa_ch.number() as u8,
                    lna: fem_pin(&*lna),
                    lna_ch: lna_ch.number() as u8,
                    pdn: fem_pin(&*pdn),
                    pdn_ch: pdn_ch.number() as u8,
                    mode: fem_pin(&*mode),
                },
                _pins: PhantomData,
            }
        }
    }

    pub(super) fn set(
        cfg: raw::mpsl_fem_nrf21540_config_t,
        pa: raw::mpsl_fem_gpiote_pin_config_t,
        lna: raw::mpsl_fem_gpiote_pin_config_t,
        pdn: raw::mpsl_fem_gpiote_pin_config_t,
        mode: raw::mpsl_fem_gpio_pin_config_t,
    ) -> i32 {
        let iface = raw::mpsl_fem_nrf21540_gpio_interface_config_t {
            fem_config: cfg,
            pa_pin_config: pa,
            lna_pin_config: lna,
            pdn_pin_config: pdn,
            mode_pin_config: mode,
            ppi_channels: [14, 15],
        };
        unsafe {
            raw::mpsl_fem_enable();
            raw::mpsl_fem_nrf21540_gpio_interface_config_set(&iface)
        }
    }
}

#[cfg(feature = "_nrf54l")]
mod chip {
    use super::*;

    /// Peripherals owned by the nRF21540 FEM driver.
    pub struct Peripherals<'d> {
        _ppi10_ch12: Peri<'d, peripherals::PPI10_CH12>,
        _ppi10_ch13: Peri<'d, peripherals::PPI10_CH13>,
        _ppi10_ch14: Peri<'d, peripherals::PPI10_CH14>,
        _egu10_ch0: Peri<'d, peripherals::EGU10_CH0>,
        _egu10_ch1: Peri<'d, peripherals::EGU10_CH1>,
        _egu10_ch2: Peri<'d, peripherals::EGU10_CH2>,
        _ppi20_ch12: Peri<'d, peripherals::PPI20_CH12>,
        _ppi20_ch13: Peri<'d, peripherals::PPI20_CH13>,
        _ppi20_ch14: Peri<'d, peripherals::PPI20_CH14>,
        _ppi20_ch15: Peri<'d, peripherals::PPI20_CH15>,
        _ppib11_ch12: Peri<'d, peripherals::PPIB11_CH12>,
        _ppib11_ch13: Peri<'d, peripherals::PPIB11_CH13>,
        _ppib11_ch14: Peri<'d, peripherals::PPIB11_CH14>,
        _ppib11_ch15: Peri<'d, peripherals::PPIB11_CH15>,
        _ppib21_ch12: Peri<'d, peripherals::PPIB21_CH12>,
        _ppib21_ch13: Peri<'d, peripherals::PPIB21_CH13>,
        _ppib21_ch14: Peri<'d, peripherals::PPIB21_CH14>,
        _ppib21_ch15: Peri<'d, peripherals::PPIB21_CH15>,
        pub(super) pins: PinNumbers,
        _pins: PhantomData<&'d mut ()>,
    }

    impl<'d> Peripherals<'d> {
        /// Create a new instance of the peripherals for FEM.
        #[allow(clippy::too_many_arguments)]
        pub fn new(
            ppi10_ch12: Peri<'d, peripherals::PPI10_CH12>,
            ppi10_ch13: Peri<'d, peripherals::PPI10_CH13>,
            ppi10_ch14: Peri<'d, peripherals::PPI10_CH14>,
            egu10_ch0: Peri<'d, peripherals::EGU10_CH0>,
            egu10_ch1: Peri<'d, peripherals::EGU10_CH1>,
            egu10_ch2: Peri<'d, peripherals::EGU10_CH2>,
            ppi20_ch12: Peri<'d, peripherals::PPI20_CH12>,
            ppi20_ch13: Peri<'d, peripherals::PPI20_CH13>,
            ppi20_ch14: Peri<'d, peripherals::PPI20_CH14>,
            ppi20_ch15: Peri<'d, peripherals::PPI20_CH15>,
            ppib11_ch12: Peri<'d, peripherals::PPIB11_CH12>,
            ppib11_ch13: Peri<'d, peripherals::PPIB11_CH13>,
            ppib11_ch14: Peri<'d, peripherals::PPIB11_CH14>,
            ppib11_ch15: Peri<'d, peripherals::PPIB11_CH15>,
            ppib21_ch12: Peri<'d, peripherals::PPIB21_CH12>,
            ppib21_ch13: Peri<'d, peripherals::PPIB21_CH13>,
            ppib21_ch14: Peri<'d, peripherals::PPIB21_CH14>,
            ppib21_ch15: Peri<'d, peripherals::PPIB21_CH15>,
            pa: Peri<'d, impl gpiote::GpiotePin<Instance = peripherals::GPIOTE20>>,
            pa_ch: Peri<'d, impl gpiote::Channel<Instance = peripherals::GPIOTE20>>,
            lna: Peri<'d, impl gpiote::GpiotePin<Instance = peripherals::GPIOTE20>>,
            lna_ch: Peri<'d, impl gpiote::Channel<Instance = peripherals::GPIOTE20>>,
            pdn: Peri<'d, impl gpiote::GpiotePin<Instance = peripherals::GPIOTE20>>,
            pdn_ch: Peri<'d, impl gpiote::Channel<Instance = peripherals::GPIOTE20>>,
            mode: Peri<'d, impl Pin>,
        ) -> Self {
            Self {
                _ppi10_ch12: ppi10_ch12,
                _ppi10_ch13: ppi10_ch13,
                _ppi10_ch14: ppi10_ch14,
                _egu10_ch0: egu10_ch0,
                _egu10_ch1: egu10_ch1,
                _egu10_ch2: egu10_ch2,
                _ppi20_ch12: ppi20_ch12,
                _ppi20_ch13: ppi20_ch13,
                _ppi20_ch14: ppi20_ch14,
                _ppi20_ch15: ppi20_ch15,
                _ppib11_ch12: ppib11_ch12,
                _ppib11_ch13: ppib11_ch13,
                _ppib11_ch14: ppib11_ch14,
                _ppib11_ch15: ppib11_ch15,
                _ppib21_ch12: ppib21_ch12,
                _ppib21_ch13: ppib21_ch13,
                _ppib21_ch14: ppib21_ch14,
                _ppib21_ch15: ppib21_ch15,
                pins: PinNumbers {
                    pa: fem_pin(&*pa),
                    pa_ch: pa_ch.number() as u8,
                    lna: fem_pin(&*lna),
                    lna_ch: lna_ch.number() as u8,
                    pdn: fem_pin(&*pdn),
                    pdn_ch: pdn_ch.number() as u8,
                    mode: fem_pin(&*mode),
                },
                _pins: PhantomData,
            }
        }
    }

    const ROUTE_CHANNELS: u32 = (1 << 12) | (1 << 13) | (1 << 14) | (1 << 15);

    pub(super) fn set(
        cfg: raw::mpsl_fem_nrf21540_config_t,
        pa: raw::mpsl_fem_gpiote_pin_config_t,
        lna: raw::mpsl_fem_gpiote_pin_config_t,
        pdn: raw::mpsl_fem_gpiote_pin_config_t,
        mode: raw::mpsl_fem_gpio_pin_config_t,
    ) -> i32 {
        let iface = raw::mpsl_fem_nrf21540_gpio_interface_config_t {
            fem_config: cfg,
            pa_pin_config: pa,
            lna_pin_config: lna,
            pdn_pin_config: pdn,
            mode_pin_config: mode,
            dppi_channels: [12, 13, 14],
            egu_instance_no: 0,
            egu_channels: [0, 1, 2],
        };

        hwres::set(ROUTE_CHANNELS, ROUTE_CHANNELS);
        let ret = unsafe {
            raw::mpsl_fem_enable();
            raw::mpsl_fem_nrf21540_gpio_interface_config_set(&iface)
        };
        hwres::set(0, 0);
        ret
    }
}

// PPI channel allocation for nrf54l
pub use chip::Peripherals;

/// nRF21540 front-end module in GPIO mode.
pub struct Nrf21540Gpio<'d> {
    _p: Peripherals<'d>,
}

impl<'d> Nrf21540Gpio<'d> {
    /// Create a new instance of the FEM.
    pub fn new(_mpsl: &MultiprotocolServiceLayer<'d>, p: Peripherals<'d>, config: Config) -> Result<Self, Error> {
        let n = &p.pins;
        let pa_cfg = gpiote_pin_config(n.pa, n.pa_ch, config.pa_active_high);
        let lna_cfg = gpiote_pin_config(n.lna, n.lna_ch, config.lna_active_high);
        let pdn_cfg = gpiote_pin_config(n.pdn, n.pdn_ch, config.pdn_active_high);
        let mode_cfg = raw::mpsl_fem_gpio_pin_config_t {
            gpio_pin: n.mode,
            enable: true,
            active_high: config.mode_active_high,
        };
        let ret = chip::set(fem_config(&config), pa_cfg, lna_cfg, pdn_cfg, mode_cfg);
        RetVal::from(ret).to_result()?;
        Ok(Self { _p: p })
    }
}

impl Drop for Nrf21540Gpio<'_> {
    fn drop(&mut self) {
        unsafe { raw::mpsl_fem_cleanup() };
    }
}
