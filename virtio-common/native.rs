//! Legacy VirtIO block commands over an already bound queue. The provider
//! chooses a disk by GPT identity before enabling any mutating commands.
use mochi_user_platform::domain::{Connection, Failure};

const INPUT: u64 = 4;
const OUTPUT: u64 = 5;
const COMMAND: u64 = 6;
const READ: u64 = 0;
const WRITE: u64 = 1;
const FLUSH: u64 = 4;
const READ_ONLY: u64 = 1 << 5;
const BLOCK_SIZE: u64 = 1 << 6;
const CAN_FLUSH: u64 = 1 << 9;

#[derive(Clone, Copy)]
pub(crate) struct Disk {
    pub index: u64,
    pub sectors: u64,
    features: u64,
    sector_size: u32,
}

impl Disk {
    pub(crate) fn probe(link: &Connection, index: u64) -> Result<Option<Self>, Failure> {
        let mut config = [0; 24];
        let flags = link.exchange(2, index, &mut config)?;
        if flags == 0 {
            return Ok(None);
        }
        if flags >> 32 != 1 || index > 16 {
            return Err(Failure::Invalid);
        }
        let sectors = u64::from_le_bytes(config[..8].try_into().unwrap());
        let sector_size = if flags & BLOCK_SIZE == 0 {
            512
        } else {
            u32::from_le_bytes(config[20..].try_into().unwrap())
        };
        if sectors == 0
            || sectors > u64::MAX / 512
            || !(512..=4096).contains(&sector_size)
            || !sector_size.is_power_of_two()
            || sectors * 512 % u64::from(sector_size) != 0
        {
            return Err(Failure::Invalid);
        }
        Ok(Some(Self {
            index,
            sectors,
            features: flags,
            sector_size,
        }))
    }

    pub(crate) fn select(self, link: &Connection) -> Result<(), Failure> {
        if self.sector_size != 512
            || self.features & READ_ONLY != 0
            || link.exchange(3, self.index, &mut [])? != 0
        {
            return Err(Failure::Invalid);
        }
        Ok(())
    }

    pub(crate) fn io(
        self,
        link: &Connection,
        write: bool,
        first: u64,
        bytes: &mut [u8],
    ) -> Result<u64, Failure> {
        if bytes.len() > 4096
            || bytes.is_empty()
            || bytes.len() % 512 != 0
            || first
                .checked_add((bytes.len() / 512) as u64)
                .is_none_or(|end| end > self.sectors)
            || (write && self.features & READ_ONLY != 0)
        {
            return Err(Failure::Invalid);
        }
        // VirtIO addresses sectors in 512-byte units even on 4Kn devices.
        // Probe reads may cover part of a block. Never expand a write.
        let logical = self.sector_size as usize;
        let offset = (first % (logical / 512) as u64) as usize * 512;
        let length = (offset + bytes.len()).next_multiple_of(logical);
        if length != bytes.len() {
            if write || length > 4096 {
                return Err(Failure::Invalid);
            }
            let mut block = [0; 4096];
            let start = first - (offset / 512) as u64;
            let result = link.exchange(INPUT | self.index << 8, start, &mut block[..length])?;
            bytes.copy_from_slice(&block[offset..offset + bytes.len()]);
            return Ok(result);
        }
        let (direction, command) = if write {
            (OUTPUT, WRITE)
        } else {
            (INPUT, READ)
        };
        link.exchange(direction | self.index << 8 | command << 16, first, bytes)
    }

    pub(crate) fn flush(self, link: &Connection) -> Result<u64, Failure> {
        if self.features & CAN_FLUSH == 0 {
            return Err(Failure::Invalid);
        }
        link.exchange(COMMAND | self.index << 8 | FLUSH << 16, 0, &mut [])
    }

    pub(crate) fn inventory(self, link: &Connection, bytes: &mut [u8]) -> Result<u64, Failure> {
        if bytes.len() != 40 || bytes[2..8] != [0; 6] || bytes[16..] != [0; 24] {
            return Err(Failure::Invalid);
        }
        let operation = u16::from_le_bytes(bytes[..2].try_into().unwrap());
        let index = u64::from_le_bytes(bytes[8..16].try_into().unwrap());
        bytes.fill(0);
        if index > 16 {
            return Err(Failure::Invalid);
        }
        match operation {
            mnu_abi::STORAGE_CONTROL_LIST_AUXILIARY => {
                let slot = index + u64::from(index >= self.index);
                if let Some(other) = Self::probe(link, slot)? {
                    bytes[8..16].copy_from_slice(&(other.sectors * 512).to_le_bytes());
                    bytes[16..24].copy_from_slice(&u64::from(other.sector_size).to_le_bytes());
                    bytes[24..32]
                        .copy_from_slice(&u64::from(other.features & READ_ONLY != 0).to_le_bytes());
                    return Ok(0);
                }
            }
            mnu_abi::STORAGE_CONTROL_LIST_DEVICE => {}
            _ => return Err(Failure::Invalid),
        }
        bytes[..4].copy_from_slice(&mnu_abi::STORAGE_STATUS_END.to_le_bytes());
        Ok(0)
    }
}
