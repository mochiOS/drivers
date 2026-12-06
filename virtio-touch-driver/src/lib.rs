#![no_std]

use mochi_user_platform::input::{RawTouchContact, TouchPhase};

pub const INPUT_EVENT_LEN: usize = 8;
pub const MAX_SLOTS: usize = 32;
pub const ABS_MT_SLOT: u16 = 0x2f;
pub const ABS_MT_POSITION_X: u16 = 0x35;
pub const ABS_MT_POSITION_Y: u16 = 0x36;
pub const ABS_MT_TRACKING_ID: u16 = 0x39;

const EV_SYN: u16 = 0;
const EV_ABS: u16 = 3;
const SYN_REPORT: u16 = 0;
const SYN_DROPPED: u16 = 3;

#[derive(Clone, Copy)]
pub struct Axis {
    min: i32,
    max: i32,
}

impl Axis {
    pub fn new(min: i32, max: i32) -> Option<Self> {
        (min < max).then_some(Self { min, max })
    }

    fn normalize(self, value: i32) -> u16 {
        let value = i64::from(value.clamp(self.min, self.max));
        let min = i64::from(self.min);
        ((value - min) * i64::from(u16::MAX) / (i64::from(self.max) - min)) as u16
    }
}

#[derive(Clone, Copy, Default)]
struct Slot {
    tracking: Option<u32>,
    x: Option<i32>,
    y: Option<i32>,
    published: Option<(u32, RawTouchContact)>,
}

pub struct TouchDecoder {
    slots: [Slot; MAX_SLOTS],
    slot_count: usize,
    selected: Option<usize>,
    x_axis: Axis,
    y_axis: Axis,
    awaiting_report: bool,
}

impl TouchDecoder {
    pub fn new(slot_count: usize, x_axis: Axis, y_axis: Axis) -> Option<Self> {
        (1..=MAX_SLOTS).contains(&slot_count).then(|| Self {
            slots: [Slot::default(); MAX_SLOTS],
            slot_count,
            selected: Some(0),
            x_axis,
            y_axis,
            awaiting_report: false,
        })
    }

    pub fn receive(&mut self, bytes: [u8; INPUT_EVENT_LEN], mut emit: impl FnMut(RawTouchContact)) {
        let kind = u16::from_le_bytes([bytes[0], bytes[1]]);
        let code = u16::from_le_bytes([bytes[2], bytes[3]]);
        let value = i32::from_le_bytes([bytes[4], bytes[5], bytes[6], bytes[7]]);
        match (kind, code) {
            (EV_SYN, SYN_DROPPED) => {
                self.cancel(emit);
                self.awaiting_report = true;
            }
            (EV_SYN, SYN_REPORT) => {
                if !core::mem::take(&mut self.awaiting_report) {
                    self.publish(&mut emit);
                }
            }
            (EV_ABS, ABS_MT_SLOT) if !self.awaiting_report => {
                self.selected = usize::try_from(value)
                    .ok()
                    .filter(|&slot| slot < self.slot_count);
            }
            (EV_ABS, _) if !self.awaiting_report => {
                let Some(index) = self.selected else { return };
                let slot = &mut self.slots[index];
                match code {
                    ABS_MT_TRACKING_ID if value >= -1 => slot.tracking = u32::try_from(value).ok(),
                    ABS_MT_POSITION_X => slot.x = Some(value),
                    ABS_MT_POSITION_Y => slot.y = Some(value),
                    _ => {}
                }
            }
            _ => {}
        }
    }

    fn publish(&mut self, emit: &mut impl FnMut(RawTouchContact)) {
        for (id, slot) in self.slots[..self.slot_count].iter_mut().enumerate() {
            if let Some((tracking, previous)) = slot.published
                && slot.tracking != Some(tracking)
            {
                emit(RawTouchContact {
                    phase: TouchPhase::Ended,
                    ..previous
                });
                slot.published = None;
            }
            let (Some(tracking), Some(x), Some(y)) = (slot.tracking, slot.x, slot.y) else {
                continue;
            };
            let x = self.x_axis.normalize(x);
            let y = self.y_axis.normalize(y);
            if let Some((_, previous)) = slot.published
                && (previous.x, previous.y) == (x, y)
            {
                continue;
            }
            let contact = RawTouchContact {
                id: id as u32,
                phase: if slot.published.is_some() {
                    TouchPhase::Moved
                } else {
                    TouchPhase::Started
                },
                x,
                y,
            };
            slot.published = Some((tracking, contact));
            emit(contact);
        }
    }

    pub fn cancel(&mut self, mut emit: impl FnMut(RawTouchContact)) {
        for slot in &mut self.slots[..self.slot_count] {
            if let Some((_, previous)) = slot.published {
                emit(RawTouchContact {
                    phase: TouchPhase::Cancelled,
                    ..previous
                });
            }
            *slot = Slot::default();
        }
        // The device must identify a slot again after a lost frame.
        self.selected = None;
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use self::std::vec::Vec;
    use super::*;

    fn decoder() -> TouchDecoder {
        TouchDecoder::new(
            2,
            Axis::new(0, 1000).unwrap(),
            Axis::new(-100, 100).unwrap(),
        )
        .unwrap()
    }

    fn push(
        decoder: &mut TouchDecoder,
        out: &mut Vec<RawTouchContact>,
        kind: u16,
        code: u16,
        value: i32,
    ) {
        let mut bytes = [0; INPUT_EVENT_LEN];
        bytes[..2].copy_from_slice(&kind.to_le_bytes());
        bytes[2..4].copy_from_slice(&code.to_le_bytes());
        bytes[4..].copy_from_slice(&value.to_le_bytes());
        decoder.receive(bytes, |event| out.push(event));
    }

    fn begin(decoder: &mut TouchDecoder, out: &mut Vec<RawTouchContact>, slot: i32, id: i32) {
        for (code, value) in [
            (ABS_MT_SLOT, slot),
            (ABS_MT_TRACKING_ID, id),
            (ABS_MT_POSITION_X, 500),
            (ABS_MT_POSITION_Y, 0),
        ] {
            push(decoder, out, EV_ABS, code, value);
        }
    }

    #[test]
    fn contacts_wait_for_report_and_move_independently() {
        let mut decoder = decoder();
        let mut out = Vec::new();
        begin(&mut decoder, &mut out, 0, 45);
        begin(&mut decoder, &mut out, 1, 46);
        assert!(out.is_empty());
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(
            out.as_slice(),
            [
                RawTouchContact {
                    id: 0,
                    phase: TouchPhase::Started,
                    x: 32_767,
                    y: 32_767
                },
                RawTouchContact {
                    id: 1,
                    phase: TouchPhase::Started,
                    x: 32_767,
                    y: 32_767
                },
            ]
        );
        push(&mut decoder, &mut out, EV_ABS, ABS_MT_POSITION_X, 1000);
        push(&mut decoder, &mut out, EV_ABS, ABS_MT_SLOT, 0);
        push(&mut decoder, &mut out, EV_ABS, ABS_MT_TRACKING_ID, -1);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(out[2].phase, TouchPhase::Ended);
        assert_eq!(
            out[3],
            RawTouchContact {
                id: 1,
                phase: TouchPhase::Moved,
                x: 65_535,
                y: 32_767
            }
        );
    }

    #[test]
    fn invalid_slots_are_ignored_and_lost_frames_cancel_live_contacts() {
        let mut decoder = decoder();
        let mut out = Vec::new();
        begin(&mut decoder, &mut out, 1, 46);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        begin(&mut decoder, &mut out, 8, 99);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(out.len(), 1);
        push(&mut decoder, &mut out, EV_SYN, SYN_DROPPED, 0);
        begin(&mut decoder, &mut out, 1, 12);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(
            out[1],
            RawTouchContact {
                phase: TouchPhase::Cancelled,
                ..out[0]
            }
        );
        assert_eq!(out.len(), 2);
        begin(&mut decoder, &mut out, 1, 17);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(out[2].phase, TouchPhase::Started);
    }

    #[test]
    fn slot_reassignment_ends_old_contact_even_when_the_axes_are_unchanged() {
        let mut decoder = decoder();
        let mut out = Vec::new();
        begin(&mut decoder, &mut out, 0, 41);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        push(&mut decoder, &mut out, EV_ABS, ABS_MT_TRACKING_ID, 42);
        push(&mut decoder, &mut out, EV_SYN, SYN_REPORT, 0);
        assert_eq!(out.len(), 3);
        assert_eq!(
            out[1],
            RawTouchContact {
                phase: TouchPhase::Ended,
                ..out[0]
            }
        );
        assert_eq!(out[2], out[0]);
    }
}
