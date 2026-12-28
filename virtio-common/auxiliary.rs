//! A build may provision an immutable secondary volume. Its device manifest
//! and contents travel with the verified image. No discovery by disk number.
const VOLUME: &[u8] = include_bytes!(env!("MOCHIOS_AUX_VOLUME"));
const _: () = assert!(!VOLUME.is_empty() && VOLUME.len() % 512 == 0);

pub fn exchange(op: u64, frame: &mut [u8]) -> Result<(), i32> {
    let (argument, data) = frame.split_at_mut_checked(8).ok_or(-22)?;
    let first = u64::from_le_bytes(argument[..].try_into().map_err(|_| -22)?);
    let value = match op {
        0x504c_5502 if first == 0 && data.len() == 256 => {
            let fields = b"org.mochios.storage.block\0block\0org.mochios.block\0storage\0";
            data.fill(0);
            data[..4].copy_from_slice(&1u32.to_le_bytes());
            data[4..4 + fields.len()].copy_from_slice(fields);
            1
        }
        1 if first == 0 && data.is_empty() => (1 << 62) | (VOLUME.len() / 512) as u64,
        8 if first == 0 && data.is_empty() => 0,
        2 if !data.is_empty() && data.len() % 512 == 0 => {
            let offset = usize::try_from(first)
                .ok()
                .and_then(|n| n.checked_mul(512))
                .ok_or(-22)?;
            let source = VOLUME
                .get(offset..)
                .and_then(|tail| tail.get(..data.len()))
                .ok_or(-22)?;
            data.copy_from_slice(source);
            0
        }
        _ => return Err(-30),
    };
    argument.copy_from_slice(&value.to_le_bytes());
    Ok(())
}
