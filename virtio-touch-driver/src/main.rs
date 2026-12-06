#![no_std]
#![no_main]

extern crate alloc;

use core::arch::global_asm;
use mochi_user_platform as platform;
use platform::input::{RAW_INPUT_HANDLE_KEY, RawTouchContact};

mod device;
#[path = "../../virtio-common/dma.rs"]
mod dma;
#[path = "../../virtio-common/pci.rs"]
mod pci;

global_asm!(
    r#"
    .global _start
_start:
    xor rbp, rbp
    mov rdi, rsp
    and rsp, -16
    call virtio_touch_main
1:
    hlt
    jmp 1b
"#
);

#[unsafe(no_mangle)]
pub extern "C" fn virtio_touch_main(stack: *const usize) -> ! {
    unsafe {
        let _ = platform::logger::init_from_initial_stack(stack);
    }
    let Ok(endpoint) = platform::handle::inherited(RAW_INPUT_HANDLE_KEY) else {
        platform::process::exit(1);
    };
    let mut device = match device::InputDevice::initialize() {
        Ok(Some(device)) => device,
        Ok(None) => platform::process::exit(0),
        Err(error) => {
            let _ = platform::logger::write_status_fmt(format_args!(
                "virtio-touch.driver: init failed: {error}\n"
            ));
            platform::process::exit(1);
        }
    };
    let _ = platform::logger::write_status_fmt(format_args!(
        "virtio-touch.driver: contact device ready\n"
    ));
    loop {
        match device.poll(|contact| send_contact(u64::from(endpoint), contact)) {
            Ok(0) => {
                let _ = platform::thread::sleep_milliseconds(4);
            }
            Ok(_) => platform::thread::yield_now(),
            Err(error) => {
                let _ = platform::logger::write_status_fmt(format_args!(
                    "virtio-touch.driver: stopped: {error}\n"
                ));
                drop(device);
                platform::process::exit(1);
            }
        }
    }
}

fn send_contact(
    endpoint: u64,
    contact: RawTouchContact,
) -> Result<(), plugkit::virtio::VirtioError> {
    use mochi_user_syscall::NativeError;
    use plugkit::virtio::VirtioError;
    let message = contact.encode();
    for _ in 0..256 {
        match platform::ipc::send_object_handles(
            endpoint,
            &message,
            &platform::ipc::IpcObjectHandles::default(),
        ) {
            Ok(_) => return Ok(()),
            Err(error) if error.native_error() == Some(NativeError::NotReady) => {
                platform::thread::yield_now()
            }
            Err(_) => return Err(VirtioError::AccessFailed),
        }
    }
    Err(VirtioError::CommandTimeout)
}
