//! Legacy VirtIO block commands over an already bound queue. The provider
//! chooses a disk by GPT identity before enabling any mutating commands.
use super::{BootDisk, Failure, Link};
use mnu_abi::boot_media::{
    SECTOR_BYTES,
    virtqueue::{self, COMMAND, INPUT, MAX_DEVICES, OUTPUT},
};
use mnu_abi::{DeviceControlRequest, DeviceControlResponse};

const READ: u32 = 0;
const WRITE: u32 = 1;
const FLUSH: u32 = 4;
const READ_ONLY: u64 = 1 << 5;
const BLOCK_SIZE: u64 = 1 << 6;
const CAN_FLUSH: u64 = 1 << 9;

#[derive(Clone, Copy)]
pub(crate) struct Disk {
    index: u8,
    sectors: u64,
    features: u64,
    sector_size: u32,
}

impl BootDisk for Disk {
    const LIMIT: u64 = MAX_DEVICES as u64;

    fn sectors(self) -> u64 {
        self.sectors
    }

    fn probe(link: &dyn Link, index: u64) -> Result<Option<Self>, Failure> {
        let mut config = [0; virtqueue::CONFIG_BYTES];
        let flags = link.exchange(virtqueue::PROBE, index, &mut config)?;
        if flags == 0 {
            return Ok(None);
        }
        if flags & !u64::from(u32::MAX) != virtqueue::PRESENT || index >= MAX_DEVICES as u64 {
            return Err(Failure::Invalid);
        }
        let sectors = u64::from_le_bytes(config[..8].try_into().unwrap());
        let sector_size = if flags & BLOCK_SIZE == 0 {
            SECTOR_BYTES as u32
        } else {
            u32::from_le_bytes(config[20..].try_into().unwrap())
        };
        if sectors == 0
            || sectors > u64::MAX / SECTOR_BYTES as u64
            || !(SECTOR_BYTES as u32..=4096).contains(&sector_size)
            || !sector_size.is_power_of_two()
            || sectors * SECTOR_BYTES as u64 % u64::from(sector_size) != 0
        {
            return Err(Failure::Invalid);
        }
        Ok(Some(Self {
            index: index as u8,
            sectors,
            features: flags,
            sector_size,
        }))
    }

    fn select(self, link: &dyn Link) -> Result<(), Failure> {
        if self.sector_size != SECTOR_BYTES as u32
            || self.features & READ_ONLY != 0
            || link.exchange(virtqueue::SELECT, u64::from(self.index), &mut [])? != 0
        {
            return Err(Failure::Invalid);
        }
        Ok(())
    }

    fn io(
        self,
        link: &dyn Link,
        write: bool,
        first: u64,
        bytes: &mut [u8],
    ) -> Result<u64, Failure> {
        if bytes.len() > 4096
            || bytes.is_empty()
            || bytes.len() % SECTOR_BYTES != 0
            || first
                .checked_add((bytes.len() / SECTOR_BYTES) as u64)
                .is_none_or(|end| end > self.sectors)
            || (write && self.features & READ_ONLY != 0)
        {
            return Err(Failure::Invalid);
        }
        // VirtIO addresses sectors in 512-byte units even on 4Kn devices.
        // Probe reads may cover part of a block. Never expand a write.
        let logical = self.sector_size as usize;
        let offset = (first % (logical / SECTOR_BYTES) as u64) as usize * SECTOR_BYTES;
        let length = (offset + bytes.len()).next_multiple_of(logical);
        if length != bytes.len() {
            if write || length > 4096 {
                return Err(Failure::Invalid);
            }
            let mut block = [0; 4096];
            let start = first - (offset / SECTOR_BYTES) as u64;
            let result = link.exchange(
                virtqueue::transfer(INPUT, self.index, READ),
                start,
                &mut block[..length],
            )?;
            bytes.copy_from_slice(&block[offset..offset + bytes.len()]);
            return Ok(result);
        }
        let (direction, command) = if write {
            (OUTPUT, WRITE)
        } else {
            (INPUT, READ)
        };
        link.exchange(
            virtqueue::transfer(direction, self.index, command),
            first,
            bytes,
        )
    }

    fn flush(self, link: &dyn Link) -> Result<u64, Failure> {
        if self.features & CAN_FLUSH == 0 {
            return Err(Failure::Invalid);
        }
        link.exchange(virtqueue::transfer(COMMAND, self.index, FLUSH), 0, &mut [])
    }

    fn inventory(self, link: &dyn Link, bytes: &mut [u8]) -> Result<u64, Failure> {
        let request = DeviceControlRequest::decode(bytes).ok_or(Failure::Invalid)?;
        let [index, 0, 0, 0] = request.arguments else {
            return Err(Failure::Invalid);
        };
        if request.device_id != 0 || index >= MAX_DEVICES as u64 {
            return Err(Failure::Invalid);
        }
        let mut reply = DeviceControlResponse {
            status: mnu_abi::STORAGE_STATUS_END,
            ..Default::default()
        };
        match request.operation {
            mnu_abi::STORAGE_CONTROL_LIST_AUXILIARY => {
                let slot = index + u64::from(index >= u64::from(self.index));
                if let Some(other) = Self::probe(link, slot)? {
                    reply.status = mnu_abi::STORAGE_STATUS_OK;
                    reply.values = [
                        other.sectors * SECTOR_BYTES as u64,
                        u64::from(other.sector_size),
                        u64::from(other.features & READ_ONLY != 0),
                        0,
                    ];
                }
            }
            mnu_abi::STORAGE_CONTROL_LIST_DEVICE => {}
            _ => return Err(Failure::Invalid),
        }
        bytes.copy_from_slice(&reply.encode());
        Ok(0)
    }
}
