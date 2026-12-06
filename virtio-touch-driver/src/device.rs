use mochi_user_platform as platform;
use platform::input::RawTouchContact;
use plugkit::virtio::{
    CapabilityRegion, Descriptor, DeviceStatus, DmaMemory, FeatureSet, PciAddress,
    PciTransportAccess, SplitVirtqueue, VirtioDevice, VirtioError, VirtioPciTransport,
    VirtioResult, VirtqueueLayout,
};
use virtio_touch_driver::{
    ABS_MT_POSITION_X, ABS_MT_POSITION_Y, ABS_MT_SLOT, Axis, INPUT_EVENT_LEN, MAX_SLOTS,
    TouchDecoder,
};

use crate::{
    dma::DmaRegion,
    pci::{self, MappedBars},
};

const VIRTIO_INPUT_DEVICE_ID: u16 = 0x1052;
const VIRTIO_F_VERSION_1: u64 = 1 << 32;
const EVENT_QUEUE: u16 = 0;
const MAX_QUEUE_SIZE: u16 = 64;
const INPUT_CFG_ABS_INFO: u8 = 0x12;

pub(crate) struct InputDevice {
    device: VirtioDevice<MappedBars>,
    address: PciAddress,
    queue: SplitVirtqueue<DmaRegion>,
    notify: u16,
    data: DmaRegion,
    buffers: [Option<u16>; MAX_QUEUE_SIZE as usize],
    decoder: TouchDecoder,
}

impl InputDevice {
    pub(crate) fn initialize() -> VirtioResult<Option<Self>> {
        let Some((caps, bars, address)) = pci::connect(VIRTIO_INPUT_DEVICE_ID)? else {
            return Ok(None);
        };
        let config = caps.device.ok_or(VirtioError::InvalidCapabilityLength)?;
        let mut device = VirtioDevice::new(VirtioPciTransport::new(caps, bars));
        device.begin_initialization()?;
        let version = FeatureSet::new(VIRTIO_F_VERSION_1);
        device.negotiate_features(version, version)?;
        let Some((min_slot, max_slot)) = axis_range(&mut device, config, ABS_MT_SLOT)? else {
            return Ok(None);
        };
        let slots = usize::try_from(max_slot)
            .ok()
            .and_then(|max| max.checked_add(1))
            .filter(|&slots| min_slot == 0 && slots <= MAX_SLOTS)
            .ok_or(VirtioError::InvalidCapabilityLength)?;
        let x = query_axis(&mut device, config, ABS_MT_POSITION_X)?;
        let y = query_axis(&mut device, config, ABS_MT_POSITION_Y)?;
        let decoder = TouchDecoder::new(slots, x, y).ok_or(VirtioError::InvalidCapabilityLength)?;

        let maximum = device
            .transport_mut()
            .queue_max_size(EVENT_QUEUE)?
            .min(MAX_QUEUE_SIZE);
        if maximum < 2 {
            return Err(VirtioError::InvalidQueueSize);
        }
        let size = 1 << (15 - maximum.leading_zeros());
        let layout = VirtqueueLayout::calculate(size)?;
        let queue = SplitVirtqueue::new(allocate(layout.total_size)?, size)?;
        let data = allocate(usize::from(size) * INPUT_EVENT_LEN)?;
        let notify = device.transport_mut().configure_queue(
            EVENT_QUEUE,
            size,
            queue.descriptor_address()?,
            queue.available_address()?,
            queue.used_address()?,
        )?;
        let mut input = Self {
            device,
            address,
            queue,
            notify,
            data,
            buffers: [None; MAX_QUEUE_SIZE as usize],
            decoder,
        };
        for slot in 0..usize::from(size) {
            input.post(slot)?;
        }
        input.device.finish_initialization()?;
        input
            .device
            .transport_mut()
            .notify_queue(EVENT_QUEUE, notify)?;
        Ok(Some(input))
    }

    fn post(&mut self, slot: usize) -> VirtioResult<()> {
        let offset = (slot * INPUT_EVENT_LEN) as u64;
        let address = self
            .data
            .device_address()
            .checked_add(offset)
            .ok_or(VirtioError::ArithmeticOverflow)?;
        self.buffers[slot] = Some(self.queue.enqueue(&[Descriptor {
            address,
            length: INPUT_EVENT_LEN as u32,
            device_writable: true,
        }])?);
        Ok(())
    }

    pub(crate) fn poll(
        &mut self,
        mut publish: impl FnMut(RawTouchContact) -> VirtioResult<()>,
    ) -> VirtioResult<usize> {
        if self
            .device
            .transport_mut()
            .read_status()?
            .contains(DeviceStatus::DEVICE_NEEDS_RESET)
        {
            return Err(VirtioError::DeviceResetFailed);
        }
        let mut changed = 0;
        while changed < usize::from(self.queue.size()) {
            let Some(used) = self.queue.pop_used()? else {
                break;
            };
            if used.written as usize != INPUT_EVENT_LEN {
                return Err(VirtioError::InvalidDescriptor);
            }
            let slot = self
                .buffers
                .iter()
                .position(|head| *head == Some(used.head))
                .ok_or(VirtioError::InvalidUsedIndex)?;
            self.buffers[slot] = None;
            self.data.sync_for_cpu()?;
            let start = slot * INPUT_EVENT_LEN;
            let event = self.data.bytes()[start..start + INPUT_EVENT_LEN]
                .try_into()
                .map_err(|_| VirtioError::DmaBufferTooSmall)?;
            self.post(slot)?;
            let mut result = Ok(());
            self.decoder.receive(event, |contact| {
                if result.is_ok() {
                    result = publish(contact);
                }
            });
            result?;
            changed += 1;
        }
        if changed != 0 {
            self.device
                .transport_mut()
                .notify_queue(EVENT_QUEUE, self.notify)?;
        }
        let isr = self.device.transport().capabilities().isr;
        let _ = self
            .device
            .transport_mut()
            .access_mut()
            .read_u8(isr.bar, isr.offset)?;
        Ok(changed)
    }
}

impl Drop for InputDevice {
    fn drop(&mut self) {
        if self.device.reset().is_err() {
            // Keep the queues mapped while DMA can still be issued.
            while pci::disable_bus_master(self.address).is_err() && self.device.reset().is_err() {
                let _ = platform::thread::sleep_milliseconds(20);
            }
        }
    }
}

fn allocate(bytes: usize) -> VirtioResult<DmaRegion> {
    DmaRegion::allocate(bytes).map_err(|_| VirtioError::AccessFailed)
}

fn query_axis(
    device: &mut VirtioDevice<MappedBars>,
    config: CapabilityRegion,
    axis: u16,
) -> VirtioResult<Axis> {
    let (min, max) =
        axis_range(device, config, axis)?.ok_or(VirtioError::InvalidCapabilityLength)?;
    Axis::new(min, max).ok_or(VirtioError::InvalidCapabilityLength)
}

fn axis_range(
    device: &mut VirtioDevice<MappedBars>,
    config: CapabilityRegion,
    axis: u16,
) -> VirtioResult<Option<(i32, i32)>> {
    if config.length < 16 {
        return Err(VirtioError::InvalidCapabilityLength);
    }
    let axis = u8::try_from(axis).map_err(|_| VirtioError::InvalidCapabilityLength)?;
    let access = device.transport_mut().access_mut();
    access.write_u8(config.bar, config.offset, INPUT_CFG_ABS_INFO)?;
    access.write_u8(config.bar, config.offset + 1, axis)?;
    let size = u32::from(access.read_u8(config.bar, config.offset + 2)?);
    if size == 0 {
        return Ok(None);
    }
    if size < 8 || size > 128 || size + 8 > config.length {
        return Err(VirtioError::InvalidCapabilityLength);
    }
    let min = access.read_u32(config.bar, config.offset + 8)? as i32;
    let max = access.read_u32(config.bar, config.offset + 12)? as i32;
    Ok(Some((min, max)))
}
