use super::*;

#[test]
fn gpio_pin_builders_match_register_layout() {
    let pc3 = GpioPin::new(3);
    assert_eq!(pc3.bit(), 0x0008);
    assert_eq!(pc3.mode_mask(), 0x00c0);
    assert_eq!(pc3.mode(PinMode::Input), 0x0000);
    assert_eq!(pc3.mode(PinMode::Output), 0x0040);
    assert_eq!(pc3.mode(PinMode::AlternateFunction), 0x0080);
    assert_eq!(pc3.mode(PinMode::Analog), 0x00c0);
    assert_eq!(pc3.pull(Pull::None), 0x0000);
    assert_eq!(pc3.pull(Pull::Up), 0x0040);
    assert_eq!(pc3.pull(Pull::Down), 0x0080);
    assert_eq!(pc3.speed(OutputSpeed::Low), 0x0000);
    assert_eq!(pc3.speed(OutputSpeed::Medium), 0x0040);
    assert_eq!(pc3.speed(OutputSpeed::High), 0x00c0);

    let pd6 = GpioPin::new(6);
    assert_eq!(pd6.otype(OutputType::PushPull), 0);
    assert_eq!(pd6.otype(OutputType::OpenDrain), 0x40);
    assert_eq!(pd6.afr_mask(), 0x0f00_0000);
    assert_eq!(pd6.afr(AlternateFunction::Af1), 0x0100_0000);

    let pa13 = GpioPin::new(13);
    assert_eq!(pa13.afr_mask(), 0x00f0_0000);
    assert_eq!(pa13.afr(AlternateFunction::Af7), 0x0070_0000);
}

#[test]
fn board_init_masks_match_expected_values() {
    let (pc3, pc4, pc5, pc6, pc7) = (
        GpioPin::new(3),
        GpioPin::new(4),
        GpioPin::new(5),
        GpioPin::new(6),
        GpioPin::new(7),
    );
    let c_clear =
        pc3.mode_mask() | pc4.mode_mask() | pc5.mode_mask() | pc6.mode_mask() | pc7.mode_mask();
    let c_set = pc3.mode(PinMode::Input)
        | pc4.mode(PinMode::Analog)
        | pc5.mode(PinMode::Output)
        | pc6.mode(PinMode::Output)
        | pc7.mode(PinMode::Output);
    assert_eq!((c_clear, c_set), (0xffc0, 0x5700));
    assert_eq!(pc5.bit() | pc6.bit() | pc7.bit(), 0xe0);

    let (pd1, pd2, pd3, pd4, pd6) = (
        GpioPin::new(1),
        GpioPin::new(2),
        GpioPin::new(3),
        GpioPin::new(4),
        GpioPin::new(6),
    );
    assert_eq!(
        pd1.afr_mask() | pd2.afr_mask() | pd3.afr_mask() | pd6.afr_mask(),
        0x0f00_fff0
    );
    assert_eq!(
        pd1.afr(AlternateFunction::Af1)
            | pd2.afr(AlternateFunction::Af7)
            | pd3.afr(AlternateFunction::Af7)
            | pd6.afr(AlternateFunction::Af1),
        0x0100_7710
    );
    assert_eq!(pd1.bit() | pd6.bit(), 0x42);
    assert_eq!(
        pd1.otype(OutputType::PushPull) | pd6.otype(OutputType::OpenDrain),
        0x40
    );
    assert_eq!(
        (pd4.mode_mask(), pd4.speed(OutputSpeed::Medium)),
        (0x0300, 0x0100)
    );
    assert_eq!(
        pd1.mode_mask() | pd2.mode_mask() | pd3.mode_mask() | pd4.mode_mask() | pd6.mode_mask(),
        0x33fc
    );
    assert_eq!(
        pd1.mode(PinMode::AlternateFunction)
            | pd2.mode(PinMode::Analog)
            | pd3.mode(PinMode::Analog)
            | pd4.mode(PinMode::Output)
            | pd6.mode(PinMode::AlternateFunction),
        0x21f8
    );
}

#[test]
fn register_bit_constants_match_datasheet() {
    assert_eq!(flash::FLASH_ACR_LATENCY_MASK, 0x7);
    assert_eq!(flash::FLASH_ACR_LATENCY_2WS, 2);
    assert_eq!(rcc::CR_HSITRIM_MASK, 0x3ff8);
    assert_eq!(rcc::FLASH_CLK_DIV_MASK, 0x7800);
    assert_eq!(rcc::FLASH_CLK_DIV_8, 7 << 11);
    assert_eq!(rcc::CFGR_HSI_PRESCALER_MASK, 0x7f3);
    assert_eq!(rcc::CFGR3_USART1SW_MASK, 0x3);
    assert_eq!(tim1::CCMR1_OC2PE, 0x0800);
    assert_eq!(tim1::CCMR1_OC2M_PWM2, 0x7000);
    assert_eq!(tim1::CR2_OIS2_SET, 0x0400);
    assert_eq!(tim1::CCER_CH2_ACTIVE_LOW, 0x00f0);
    assert_eq!(tim1::BDTR_MOE, 0x8000);
    assert_eq!(tim1::EGR_UG, 1);
    assert_eq!(tim1::CR1_ARPE, 0x0080);
    assert_eq!(tim1::CR1_CEN, 1);
    assert_eq!(iwdg::SR, 0x0c);
    assert_eq!(iwdg::SR_PVU, 1 << 0);
    assert_eq!(iwdg::SR_RVU, 1 << 1);
    assert_eq!(IWDG_SR_ADDR, 0x4000_300c);
    assert_eq!(GPIO_LCKR_ALL_PINS, 0x00ff);
    assert_eq!(GPIO_LCKR_LOCK_KEY, 1 << 16);
    assert_eq!(IOMUX_BASE, 0x4001_7c00);
    assert_eq!(IOMUX_END, 0x4001_8000);
}

#[test]
fn swd_guards_reject_protected_pins_and_allow_all_others() {
    for port in [GPIOA_BASE, GPIOB_BASE, GPIOC_BASE, GPIOD_BASE] {
        assert!(is_valid_gpio_port(port));
        for pin_idx in 0..16 {
            let pin = GpioPin::new(pin_idx);
            let is_swd = matches!(
                (port, pin_idx),
                (GPIOB_BASE | GPIOD_BASE, 5) | (GPIOA_BASE, 13 | 14)
            );
            assert_eq!(is_swd_safe_2bit(port, pin.mode_mask(), 0), !is_swd);
            assert_eq!(
                is_swd_safe_2bit(port, 0, pin.mode(PinMode::Output)),
                !is_swd
            );
            assert_eq!(is_swd_safe_1bit(port, pin.bit(), 0), !is_swd);
            assert_eq!(is_swd_safe_1bit(port, 0, pin.bit()), !is_swd);
            assert_eq!(is_swd_safe_bsrr(port, pin.bit()), !is_swd);
            assert_eq!(is_swd_safe_bsrr(port, pin.bit() << 16), !is_swd);
            if pin_idx < 8 {
                assert_eq!(is_swd_safe_afrl(port, pin.afr_mask(), 0), !is_swd);
                assert_eq!(
                    is_swd_safe_afrl(port, 0, pin.afr(AlternateFunction::Af1)),
                    !is_swd
                );
            } else {
                assert_eq!(is_swd_safe_afrh(port, pin.afr_mask(), 0), !is_swd);
                assert_eq!(
                    is_swd_safe_afrh(port, 0, pin.afr(AlternateFunction::Af1)),
                    !is_swd
                );
            }
        }
    }
    assert!(!is_valid_gpio_port(GPIO_END));
    for bad_port in [0, GPIO_END, GPIOA_BASE + 4, GPIOD_BASE + 0x400] {
        assert!(!is_swd_safe_2bit(bad_port, 0, 0));
        assert!(!is_swd_safe_1bit(bad_port, 0, 0));
        assert!(!is_swd_safe_afrl(bad_port, 0, 0));
        assert!(!is_swd_safe_afrh(bad_port, 0, 0));
        assert!(!is_swd_safe_bsrr(bad_port, 0));
        assert!(!is_swd_safe_bsrr(bad_port, 1));
    }
    // Combined set + reset halves must reject protected pins in either half.
    assert!(!is_swd_safe_bsrr(GPIOB_BASE, 1 | (1 << 21)));
    assert!(!is_swd_safe_bsrr(GPIOD_BASE, (1 << 4) | (1 << 21)));
    assert!(!is_swd_safe_bsrr(GPIOA_BASE, 1 | (1 << 29)));
    assert!(!is_swd_safe_bsrr(GPIOA_BASE, 1 | (1 << 30)));
    assert!(is_swd_safe_bsrr(GPIOB_BASE, (1 << 4) | (1 << 20)));
    assert!(is_swd_safe_bsrr(GPIOC_BASE, 0xffff_ffff));
}

#[test]
fn reset_cause_and_clock_flags_decode_cleanly() {
    assert_eq!(ResetCause::from_csr(0), ResetCause::Cold);
    assert!(!ResetCause::Cold.is_warm());
    assert!(!ResetCause::Cold.is_watchdog());

    assert_eq!(ResetCause::from_csr(rcc::CSR_SFTRSTF), ResetCause::Software);
    assert!(ResetCause::Software.is_warm());
    assert!(!ResetCause::Software.is_watchdog());

    assert_eq!(
        ResetCause::from_csr(rcc::CSR_IWDGRSTF | rcc::CSR_SFTRSTF),
        ResetCause::Watchdog
    );
    assert!(ResetCause::Watchdog.is_warm());
    assert!(ResetCause::Watchdog.is_watchdog());

    assert_eq!(
        ResetCause::from_csr(rcc::CSR_WWDGRSTF),
        ResetCause::WindowWatchdog
    );
    assert!(!ResetCause::WindowWatchdog.is_warm());
    assert!(!ResetCause::WindowWatchdog.is_watchdog());

    assert_eq!(
        ResetCause::from_csr(rcc::CSR_LPWRRSTF),
        ResetCause::LowPower
    );
    assert!(!ResetCause::LowPower.is_warm());
    assert!(!ResetCause::LowPower.is_watchdog());

    assert_eq!(
        ResetCause::from_csr(rcc::CSR_WWDGRSTF | rcc::CSR_SFTRSTF),
        ResetCause::WindowWatchdog
    );
    assert_eq!(
        ResetCause::from_csr(rcc::CSR_SFTRSTF | rcc::CSR_LPWRRSTF),
        ResetCause::Software
    );

    assert_eq!(
        (AhbClocks::GPIOA | AhbClocks::GPIOB | AhbClocks::GPIOC | AhbClocks::GPIOD).bits(),
        rcc::AHBENR_GPIOA_TO_D
    );
    assert_eq!(
        (Apb2Clocks::ADC1 | Apb2Clocks::TIM1 | Apb2Clocks::USART1).bits(),
        rcc::APB2ENR_ADC1 | rcc::APB2ENR_TIM1 | rcc::APB2ENR_USART1
    );
}

#[test]
fn validated_peripheral_configs_match_hardware_equations() {
    assert_eq!(IwdgPrescaler::Div256.raw(), iwdg::PR_DIV256);
    assert_eq!(IwdgReload::new(1335).raw(), 1335);
    assert_eq!(IwdgReload::try_new(0x0fff).map(IwdgReload::raw), Some(4095));
    assert_eq!(IwdgReload::try_new(0x1000), None);

    assert_eq!(BaudDivider::from_pclk(32_000_000, 115_200).raw(), 278);
    assert_eq!(BaudDivider::try_from_pclk(32_000_000, 0), None);
    assert_eq!(BaudDivider::try_from_pclk(32_000_000, 3_000_000), None);
    assert_eq!(BaudDivider::try_from_pclk(32_000_000, 100), None);

    assert_eq!(SysTickReload::from_hz(32_000_000, 1_000).raw(), 31_999);
    assert_eq!(SysTickReload::try_from_hz(32_000_000, 0), None);
    assert_eq!(SysTickReload::try_from_hz(32_000_000, 32_000_000), None);
    assert_eq!(SysTickReload::try_from_hz(32_000_000, 1), None);
    assert_eq!(SysTickReload::try_from_hz(10, 3), None);
    assert_eq!(
        SysTickReload::try_from_hz(10, 2).map(SysTickReload::raw),
        Some(4)
    );

    assert_eq!(tim1::duty_to_ccr2_full_range(0), 10_000);
    assert_eq!(tim1::duty_to_ccr2_full_range(1), 9_900);
    assert_eq!(tim1::duty_to_ccr2_full_range(50), 5_000);
    assert_eq!(tim1::duty_to_ccr2_full_range(100), 0);
    assert_eq!(tim1::duty_to_ccr2_full_range(250), 0);

    assert_eq!(tim1::duty_to_ccr2(0), 9999);
    assert_eq!(tim1::duty_to_ccr2(1), 9900);
    assert_eq!(tim1::duty_to_ccr2(50), 5049);
    assert_eq!(tim1::duty_to_ccr2(100), 99);
    assert_eq!(tim1::duty_to_ccr2(250), 99);
}

#[test]
fn flash_and_usart_guard_constants_are_derived_and_complete() {
    assert_eq!(FLASH_CR, 0x4002_2010);
    assert_eq!(FLASH_WRPR_ADDR, 0x4002_2020);
    assert_eq!(OPT_KEY1, flash::KEY1);
    assert_eq!(OPT_KEY2, flash::KEY2);
    assert_eq!(OPT_KEY1, 0x4567_0123);
    assert_eq!(OPT_KEY2, 0xcdef_89ab);
    assert_eq!(usart1::ISR_TC, 1 << 6);
    assert_eq!(FLASH_CR_FORBIDDEN_MASK, 0x2230);
    assert_eq!(
        flash::CR_UNSAFE_AFTER_UNLOCK,
        flash::CR_LOCK | FLASH_CR_FORBIDDEN_MASK
    );
    assert_eq!(flash::CR_UNSAFE_AFTER_UNLOCK, 0x22b0);
}

#[test]
fn hsi_trim_non_overlapping_check_covers_zero_complement_overlap_and_incomplete_pairs() {
    // Zero `HSITRIM` value bits (`10:0`) are rejected so blank or high-bit-only
    // words cannot wipe reset `HSITRIM`.
    assert!(!rcc::has_non_overlapping_hsi_trim(0x0000_0000));
    assert!(!rcc::has_non_overlapping_hsi_trim(0xffff_0000));
    assert!(!rcc::has_non_overlapping_hsi_trim(0x00ff_0000));
    assert!(!rcc::has_non_overlapping_hsi_trim(0x07ff_f800));
    assert!(!rcc::has_non_overlapping_hsi_trim(0x0000_0800));
    // Exact complement pairs with non-zero low `HSITRIM` pass.
    assert!(rcc::has_non_overlapping_hsi_trim(0x55aa_aa55));
    assert!(rcc::has_non_overlapping_hsi_trim(0xff00_00ff));
    // Overlapping bits in low and high halfwords are rejected.
    assert!(!rcc::has_non_overlapping_hsi_trim(0x0001_0001));
    assert!(!rcc::has_non_overlapping_hsi_trim(0x0100_0100));
    assert!(!rcc::has_non_overlapping_hsi_trim(0xffff_ffff));
    assert!(!rcc::has_non_overlapping_hsi_trim(0x8000_8000));
    // Incomplete (non-complement) pairs with non-zero `bits 10:0` pass.
    assert!(rcc::has_non_overlapping_hsi_trim(0x0000_00ff));
    assert!(rcc::has_non_overlapping_hsi_trim(0x0001_0002));
}

#[test]
fn register_update_enforces_field_bounds_and_disjoint_merges() {
    assert!(RegisterUpdate::EMPTY.is_empty());
    assert_eq!(RegisterUpdate::try_new(0x00c0, 0x0100), None);
    let first = RegisterUpdate::new(0x00c0, 0x0040);
    assert!(!first.is_empty());
    assert_eq!((first.clear(), first.set()), (0x00c0, 0x0040));

    let merged = first.merge(0x0300, 0x0200);
    assert_eq!((merged.clear(), merged.set()), (0x03c0, 0x0240));

    assert_eq!(first.try_merge(0x00c0, 0x0080), None);
    assert_eq!(first.try_merge(0x0080, 0x0080), None);
    assert_eq!(first.try_merge(0x0300, 0x0400), None);
}

#[test]
fn port_config_matches_all_board_init_masks() {
    const PORTA: PortConfig<GPIOA_BASE> = PortConfig::empty()
        .mode::<1>(PinMode::Output)
        .mode::<2>(PinMode::Output)
        .mode::<3>(PinMode::Output);
    const PORTB: PortConfig<GPIOB_BASE> = PortConfig::empty()
        .alternate::<4>(AlternateFunction::Af3)
        .mode::<4>(PinMode::AlternateFunction);
    const PORTC: PortConfig<GPIOC_BASE> = PortConfig::empty()
        .pull::<3>(Pull::Up)
        .alternate::<4>(AlternateFunction::Af7)
        .mode::<3>(PinMode::Input)
        .mode::<4>(PinMode::Analog)
        .mode::<5>(PinMode::Output)
        .mode::<6>(PinMode::Output)
        .mode::<7>(PinMode::Output);
    const PORTD: PortConfig<GPIOD_BASE> = PortConfig::empty()
        .alternate::<1>(AlternateFunction::Af1)
        .alternate::<2>(AlternateFunction::Af7)
        .alternate::<3>(AlternateFunction::Af7)
        .alternate::<6>(AlternateFunction::Af1)
        .otype::<1>(OutputType::PushPull)
        .otype::<6>(OutputType::OpenDrain)
        .speed::<4>(OutputSpeed::Medium)
        .mode::<1>(PinMode::AlternateFunction)
        .mode::<2>(PinMode::Analog)
        .mode::<3>(PinMode::Analog)
        .mode::<4>(PinMode::Output)
        .mode::<6>(PinMode::AlternateFunction);

    assert_eq!(
        (PORTA.moder().clear(), PORTA.moder().set()),
        (0x00fc, 0x0054)
    );
    assert!(PORTA.otyper().is_empty());
    assert!(PORTA.afrl().is_empty());
    assert!(PORTA.afrh().is_empty());

    assert_eq!(
        (PORTB.afrl().clear(), PORTB.afrl().set()),
        (0x000f_0000, 0x0003_0000)
    );
    assert_eq!(
        (PORTB.moder().clear(), PORTB.moder().set()),
        (0x0300, 0x0200)
    );
    assert!(PORTB.afrh().is_empty());

    assert_eq!(
        (PORTC.pupdr().clear(), PORTC.pupdr().set()),
        (0x00c0, 0x0040)
    );
    assert_eq!(
        (PORTC.afrl().clear(), PORTC.afrl().set()),
        (0x000f_0000, 0x0007_0000)
    );
    assert_eq!(
        (PORTC.moder().clear(), PORTC.moder().set()),
        (0xffc0, 0x5700)
    );
    assert!(PORTC.afrh().is_empty());

    assert_eq!(
        (PORTD.afrl().clear(), PORTD.afrl().set()),
        (0x0f00_fff0, 0x0100_7710)
    );
    assert_eq!((PORTD.otyper().clear(), PORTD.otyper().set()), (0x42, 0x40));
    assert_eq!(
        (PORTD.ospeedr().clear(), PORTD.ospeedr().set()),
        (0x0300, 0x0100)
    );
    assert_eq!(
        (PORTD.moder().clear(), PORTD.moder().set()),
        (0x33fc, 0x21f8)
    );
    assert!(PORTD.afrh().is_empty());
}

#[test]
fn pin_and_port_config_cover_all_60_non_swd_pins() {
    macro_rules! check_pins {
        ($port:expr => $($pin:literal),+ $(,)?) => {
            $(
                {
                    const PIN: Pin<$port, $pin> = Pin::new();
                    const CFG: PortConfig<$port> = PortConfig::empty()
                        .mode::<$pin>(PinMode::AlternateFunction)
                        .otype::<$pin>(OutputType::OpenDrain)
                        .speed::<$pin>(OutputSpeed::High)
                        .pull::<$pin>(Pull::Up)
                        .alternate::<$pin>(AlternateFunction::Af5);

                    assert_eq!(PIN.index(), $pin);
                    assert_eq!(PIN.bit(), 1_u32 << $pin);
                    assert_eq!(PIN.mode_mask(), 0b11_u32 << ($pin * 2));
                    assert_eq!(PIN.afr_mask(), 0b1111_u32 << (($pin % 8) * 4));
                    assert_eq!(PIN.uses_afrl(), $pin < 8);

                    assert_eq!(CFG.moder().clear(), PIN.mode_mask());
                    assert_eq!(CFG.moder().set(), PIN.mode(PinMode::AlternateFunction));
                    assert_eq!(CFG.otyper().clear(), PIN.bit());
                    assert_eq!(CFG.otyper().set(), PIN.otype(OutputType::OpenDrain));
                    assert_eq!(CFG.ospeedr().clear(), PIN.mode_mask());
                    assert_eq!(CFG.ospeedr().set(), PIN.speed(OutputSpeed::High));
                    assert_eq!(CFG.pupdr().clear(), PIN.mode_mask());
                    assert_eq!(CFG.pupdr().set(), PIN.pull(Pull::Up));

                    if $pin < 8 {
                        assert_eq!(CFG.afrl().clear(), PIN.afr_mask());
                        assert_eq!(CFG.afrl().set(), PIN.afr(AlternateFunction::Af5));
                        assert!(CFG.afrh().is_empty());
                    } else {
                        assert!(CFG.afrl().is_empty());
                        assert_eq!(CFG.afrh().clear(), PIN.afr_mask());
                        assert_eq!(CFG.afrh().set(), PIN.afr(AlternateFunction::Af5));
                    }
                }
            )+
        };
    }

    // All 4 ports x 16 pins = 64 pairs: 60 non-SWD verified here as `const`
    // (including PC5, which is board policy rather than platform policy);
    // the 4 SWD pins (PA13, PA14, PB5, PD5) are rejected by compile_fail doctests.
    check_pins!(GPIOA_BASE => 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 15);
    check_pins!(GPIOB_BASE => 0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15);
    check_pins!(GPIOC_BASE => 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15);
    check_pins!(GPIOD_BASE => 0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15);
}

#[test]
#[should_panic(expected = "conflicting assignment")]
fn port_config_rejects_conflicting_field_assignment() {
    let _ = PortConfig::<GPIOC_BASE>::empty()
        .mode::<3>(PinMode::Input)
        .mode::<3>(PinMode::Output);
}

#[test]
#[should_panic(expected = "conflicting assignment")]
fn port_config_rejects_conflicting_afr_assignment() {
    let _ = PortConfig::<GPIOC_BASE>::empty()
        .alternate::<4>(AlternateFunction::Af1)
        .alternate::<4>(AlternateFunction::Af7);
}
