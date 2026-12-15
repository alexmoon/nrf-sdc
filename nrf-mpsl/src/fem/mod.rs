//! Front-End Module.
use embassy_nrf::gpio::{Pin, Port};
use embassy_nrf::pac;

use crate::raw;

#[cfg(feature = "fem-nrf21540-gpio")]
pub mod gpio;

#[cfg_attr(not(feature = "fem-nrf21540-gpio"), allow(dead_code))]
pub(crate) fn fem_pin(pin: &impl Pin) -> raw::mpsl_fem_pin_t {
    let (p_port, port_no) = match pin.port() {
        Port::Port0 => (pac::P0.as_ptr(), 0),
        #[cfg(any(feature = "nrf52833", feature = "nrf52840", feature = "_nrf54l"))]
        Port::Port1 => (pac::P1.as_ptr(), 1),
        #[cfg(feature = "_nrf54l")]
        Port::Port2 => (pac::P2.as_ptr(), 2),
        #[allow(unreachable_patterns)]
        _ => panic!("unsupported GPIO port"),
    };
    raw::mpsl_fem_pin_t {
        p_port: p_port as *mut raw::NRF_GPIO_Type,
        port_no,
        port_pin: pin.pin(),
    }
}

#[cfg(feature = "_nrf54l")]
pub(crate) mod hwres {
    use core::cell::Cell;

    use embassy_nrf::pac;
    use embassy_sync::blocking_mutex::CriticalSectionMutex as Mutex;

    use crate::raw;

    struct Free {
        dppic20: u32,
        ppib11_21: u32,
    }

    static FREE: Mutex<Cell<Free>> = Mutex::new(Cell::new(Free {
        dppic20: 0,
        ppib11_21: 0,
    }));

    #[cfg_attr(not(feature = "fem-nrf21540-gpio"), allow(dead_code))]
    pub(crate) fn set(dppic20: u32, ppib11_21: u32) {
        FREE.lock(|f| f.set(Free { dppic20, ppib11_21 }));
    }

    fn take(select: impl FnOnce(&mut Free) -> Option<&mut u32>) -> Option<u8> {
        FREE.lock(|cell| {
            let mut free = cell.replace(Free {
                dppic20: 0,
                ppib11_21: 0,
            });
            let ch = select(&mut free).and_then(|mask| {
                if *mask == 0 {
                    return None;
                }
                let ch = mask.trailing_zeros();
                *mask &= !(1 << ch);
                Some(ch as u8)
            });
            cell.set(free);
            ch
        })
    }

    #[no_mangle]
    unsafe extern "C" fn mpsl_hwres_dppi_channel_alloc(p_dppic: *mut raw::NRF_DPPIC_Type, p_dppi_ch: *mut u8) -> bool {
        let addr = p_dppic as usize;
        let ch = take(|f| (addr == pac::DPPIC20.as_ptr() as usize).then_some(&mut f.dppic20));
        debug!("fem hwres: dppic {:x} -> {:?}", addr, ch);
        match ch {
            Some(ch) => {
                unsafe { p_dppi_ch.write(ch) };
                true
            }
            None => panic!("fem hwres: no free DPPI channel for DPPIC {:x}", addr),
        }
    }

    #[no_mangle]
    unsafe extern "C" fn mpsl_hwres_ppib_channel_alloc(p_ppib: *mut raw::NRF_PPIB_Type, p_ppib_ch: *mut u8) -> bool {
        let addr = p_ppib as usize;
        let ch = take(|f| {
            (addr == pac::PPIB11.as_ptr() as usize || addr == pac::PPIB21.as_ptr() as usize).then_some(&mut f.ppib11_21)
        });
        debug!("fem hwres: ppib {:x} -> {:?}", addr, ch);
        match ch {
            Some(ch) => {
                unsafe { p_ppib_ch.write(ch) };
                true
            }
            None => panic!("fem hwres: no free PPIB channel for PPIB {:x}", addr),
        }
    }
}
