//! One versioned NVS record replaces the PR's separate offset/valid keys.
//! ESP-IDF commits the single value; a checksum detects corrupt payloads.
use crate::calibration::MountCalibration;
use esp_idf_svc::nvs::{EspNvs, EspNvsPartition, NvsDefault};

pub struct NvsStorage {
    nvs: EspNvs<NvsDefault>,
}
impl NvsStorage {
    pub fn new(partition: EspNvsPartition<NvsDefault>) -> Result<Self, esp_idf_svc::sys::EspError> {
        Ok(Self {
            nvs: EspNvs::new(partition, "blackbox", true)?,
        })
    }
    pub fn load(&self) -> MountCalibration {
        let mut buf = [0u8; 16];
        self.nvs
            .get_raw("mount_v1", &mut buf)
            .ok()
            .flatten()
            .and_then(MountCalibration::decode)
            .unwrap_or_default()
    }
    pub fn save(&mut self, bytes: &[u8]) -> Result<(), ()> {
        if MountCalibration::decode(bytes).is_none() {
            return Err(());
        }
        self.nvs
            .set_raw("mount_v1", bytes)
            .map(|_| ())
            .map_err(|_| ())
    }
}

use crate::speed_profile::Profile;
impl NvsStorage {
    pub fn profile(&self, context: u32) -> Option<Profile> {
        let slot = self.nvs.get_u8("sp23slot").ok()??;
        self.slot(context, slot)
    }
    fn slot(&self, context: u32, slot: u8) -> Option<Profile> {
        let key = match slot {
            0 => "sp23a",
            1 => "sp23b",
            _ => return None,
        };
        let mut buf = [0u8; 256];
        let b = self.nvs.get_raw(key, &mut buf).ok()??;
        if b.len() < 9
            || b[..4] != context.to_le_bytes()
            || b[b.len() - 4..] != crate::calibration::checksum(&b[..b.len() - 4]).to_le_bytes()
        {
            return None;
        }
        let p: Profile = serde_json::from_slice(&b[4..b.len() - 4]).ok()?;
        p.valid().then_some(p)
    }
    pub fn save_profile(&mut self, context: u32, p: Profile) -> bool {
        if !p.valid() {
            return false;
        }
        let Ok(data) = serde_json::to_vec(&p) else {
            return false;
        };
        let mut b = context.to_le_bytes().to_vec();
        b.extend(data);
        b.extend(crate::calibration::checksum(&b).to_le_bytes());
        // Commit the selector only after reading back the inactive slot.
        let slot = match self.nvs.get_u8("sp23slot") {
            Ok(Some(0)) => 1,
            Ok(Some(1) | None) => 0,
            _ => return false,
        };
        let key = if slot == 0 { "sp23a" } else { "sp23b" };
        b.len() <= 256
            && self.nvs.set_raw(key, &b).is_ok()
            && self.slot(context, slot) == Some(p)
            && self.nvs.set_u8("sp23slot", slot).is_ok()
            && self.profile(context) == Some(p)
    }
}
