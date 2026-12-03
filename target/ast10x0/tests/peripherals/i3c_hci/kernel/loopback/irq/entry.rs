// Licensed under the Apache-2.0 license
// SPDX-License-Identifier: Apache-2.0
#![no_std]
#![no_main]

//! CM4 HyperRAM-image handoff into Pigweed. Boot runs before cortex-m-rt initializes
//! RAM; the same loader contract as the bare-metal tests applies.
use arch_arm_cortex_m::Arch;

// SAFETY: Boot is the image reset vector. It owns the core before Rust runs,
// masks inherited interrupts and resets CPU stack/MPU state before Rust runs.
// The pre-init hook below disables cache before initializing kernel data. No live kernel or DMA
// session may coexist with loading this whole replacement HyperRAM image.
core::arch::global_asm!(
    r#"
    .syntax unified
    .thumb
    .section .text.Boot,"ax",%progbits
    .global Boot
    .type Boot,%function
    .thumb_func
Boot:
    cpsid i
    ldr r0, =pw_boot_stack_high_addr
    msr msp, r0
    movs r0, #0
    msr control, r0
    isb
    ldr r1, =0xe000e010
    str r0, [r1]
    ldr r1, =0xe000ed08
    str r0, [r1]
    // Disable the loader's MPU before installing the kernel's memory policy.
    ldr r1, =0xe000ed94
    str r0, [r1]
    dsb
    isb
    ldr r1, =0xe000e180
    ldr r2, =0xe000e280
    movs r3, #8
    mvns r0, r0
1:
    str r0, [r1], #4
    str r0, [r2], #4
    subs r3, r3, #1
    bne 1b
    movs r0, #0
    msr basepri, r0
    msr faultmask, r0
    // Clear inherited pending SysTick and PendSV.
    ldr r1, =0xe000ed04
    ldr r0, =0x0a000000
    str r0, [r1]
    dsb
    isb
    cpsie i
    b Reset
    .ltorg
"#
);

/// Runs before .data/.bss initialization, following the AST10x0 early-entry
/// PAC exception. Do not access statics here. SCU000 is a silicon ID on G2.
#[cortex_m_rt::pre_init]
unsafe fn pre_init() {
    // SAFETY: Boot masked inherited IRQs; this complete replacement image owns
    // the SCU before any Rust driver or kernel task exists.
    let scu = unsafe { ast1080_pac::Scu::steal() };
    // SAFETY: these are the same G2 cache-disable values used by the working
    // I3C board setup. Apply them before initializing kernel-owned HyperRAM.
    scu.scu910().write(|w| unsafe { w.bits(0) });
    // SAFETY: disable the G2 CM4 cache controls before kernel RAM setup.
    scu.scu918().write(|w| unsafe { w.bits(0) });
    cortex_m::asm::dsb();
    cortex_m::asm::isb();
}

#[cortex_m_rt::entry]
fn main() -> ! {
    kernel::static_init_state!(static mut INIT_STATE: InitKernelState<Arch>);
    // SAFETY: cortex-m-rt invokes this entry once; ownership moves to the
    // non-returning kernel bootstrap. No other reference to INIT_STATE exists.
    kernel::main(Arch, unsafe { &mut *core::ptr::addr_of_mut!(INIT_STATE) })
}

#[unsafe(no_mangle)]
#[allow(non_snake_case)]
pub extern "C" fn pw_assert_HandleFailure() -> ! {
    cortex_m::interrupt::disable();
    bare_metal::write_all(b"TEST_RESULT:FAIL (kernel assertion)\r\n");
    loop {
        core::hint::spin_loop();
    }
}
