#![no_std]
#![no_main]

use mochi_user_platform::{
    block,
    domain::{self, Failure},
    plugkit, process,
};

const DRIVER: ::plugkit::DomainDescriptor = ::plugkit::DomainDescriptor {
    protocol: "org.mochios.block",
    major: 1,
    provides: &["storage.block.v1"],
};

core::arch::global_asm!(
    ".global _start",
    "_start:",
    "xor rbp, rbp",
    "and rsp, -16",
    "call block_main",
    "ud2",
);

#[unsafe(no_mangle)]
pub extern "C" fn block_main() -> ! {
    let Some(assignment) = plugkit::accept(DRIVER.protocol, DRIVER.major, DRIVER.provides) else {
        process::exit(1);
    };
    let link = &assignment.connection;
    let Ok(info) = link.exchange(block::INFO, 0, &mut []) else {
        process::exit(1)
    };
    let region = block::Region {
        sectors: info & !block::READ_ONLY,
        read_only: info & block::READ_ONLY != 0,
    };
    if region.sectors == 0
        || region.sectors > u64::MAX / block::SECTOR as u64
        || link.maximum() < block::SECTOR
    {
        process::exit(1);
    }
    if !assignment.ready() {
        process::exit(1);
    }
    domain::serve(
        assignment.service,
        link.generation(),
        |_, op, first, bytes| {
            if op == 0 && first == 0 && bytes.is_empty() {
                return Ok(link.maximum() as u64);
            }
            if !region.permits(op, first, bytes.len()) {
                return Err(Failure::Invalid);
            }
            if op == block::INFO {
                return Ok(info);
            }
            link.exchange(op, first, bytes)
        },
    )
}
