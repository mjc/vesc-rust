//! Link the slice for size measurements only. This binary cannot boot a board.
#![cfg_attr(target_os = "none", no_std, no_main)]
#![cfg_attr(
    not(test),
    deny(
        clippy::as_conversions,
        clippy::cast_lossless,
        clippy::cast_possible_truncation,
        clippy::cast_possible_wrap,
        clippy::cast_sign_loss
    )
)]

#[cfg(not(target_os = "none"))]
fn main() {
    eprintln!("Build lcm-size for thumbv6m-none-eabi with one board feature.");
}

#[cfg(target_os = "none")]
mod target {
    use core::mem::MaybeUninit;
    use lcm_core::Board;
    use lcm_fw::Module;

    const SELECTED: &[Board] = &[
        #[cfg(feature = "pintv")]
        Board::PintV,
        #[cfg(feature = "xrv")]
        Board::Xrv,
        #[cfg(feature = "gtv")]
        Board::Gtv,
        #[cfg(feature = "adv-p42a")]
        Board::AdvP42a,
        #[cfg(feature = "adv-dg40")]
        Board::AdvDg40,
        #[cfg(feature = "adv2")]
        Board::Adv2,
    ];
    const BOARD: Board = match SELECTED {
        &[board] => board,
        _ => panic!("select exactly one LCM board feature"),
    };

    // SAFETY: private NOLOAD section kept by budget.ld. Only reserves storage.
    #[used]
    #[unsafe(link_section = ".bss.module")]
    static MODULE: MaybeUninit<Module> = MaybeUninit::uninit();

    // SAFETY: unique entry symbol in the measurement ELF. Never a reset handler.
    #[unsafe(no_mangle)]
    pub fn lcm_probe(module: &mut Module, byte: u8, start_slot: bool) {
        if start_slot {
            core::hint::black_box(module.request(BOARD));
        } else {
            let _ = core::hint::black_box(module.push(BOARD, byte));
        }
        #[cfg(any(feature = "adv-p42a", feature = "adv-dg40"))]
        core::hint::black_box(lcm_core::encode_charge(
            start_slot,
            i16::from(byte),
            i16::from(byte),
        ));
    }

    #[panic_handler]
    fn panic(_: &core::panic::PanicInfo) -> ! {
        hk32f030m::hal::system::halt()
    }
}
