//! Pilote pour les capteurs de pression ST LPS22DF, LPS25H et LPS331AP
//! (cartes Pololu AltIMU-10 v5/v6, etc.), basé sur la librairie I2C `rppal`.
//!
//! Portage en Rust de la librairie Arduino Pololu `LPS` (fichiers `LPS.h` / `LPS.cpp`).
//!
//! ```no_run
//! use lps::{Lps, Sa0};
//!
//! let mut ps = Lps::new()?;
//! ps.init(None, Sa0::Auto)?;
//! ps.enable_default()?;
//! let p = ps.read_pressure_millibars()?;
//! println!("{p} mbar, {} m", Lps::pressure_to_altitude_meters(p, 1013.25));
//! # Ok::<(), lps::Error>(())
//! ```

use std::fmt;

use rppal::i2c::I2c;

/// Adresse 7 bits quand la broche SA0 est à l'état bas.
pub const SA0_LOW_ADDRESS: u8 = 0b101_1100;
/// Adresse 7 bits quand la broche SA0 est à l'état haut (défaut sur les cartes Pololu).
pub const SA0_HIGH_ADDRESS: u8 = 0b101_1101;

const LPS331AP_WHO_ID: u8 = 0xBB;
const LPS25H_WHO_ID: u8 = 0xBD;
const LPS22DF_WHO_ID: u8 = 0xB4;

/// Bit à positionner dans l'adresse de registre pour activer l'auto-incrément
/// (LPS25H et LPS331AP uniquement).
const AUTO_INCREMENT: u8 = 1 << 7;

/// Type de capteur.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeviceType {
    Lps331ap,
    Lps25h,
    Lps22df,
}

/// État de la broche SA0 (bit de poids faible de l'adresse I2C).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Sa0 {
    Low,
    High,
    #[default]
    Auto,
}

/// Erreurs du pilote.
#[derive(Debug)]
pub enum Error {
    /// Erreur du bus I2C (rppal).
    I2c(rppal::i2c::Error),
    /// Aucun capteur correspondant n'a été détecté.
    DeviceNotFound,
    /// `init()` n'a pas encore été appelé avec succès.
    NotInitialized,
    /// Le registre logique demandé n'existe pas sur ce capteur.
    UnsupportedRegister(Register, DeviceType),
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Error::I2c(e) => write!(f, "erreur I2C : {e}"),
            Error::DeviceNotFound => write!(f, "aucun capteur LPS détecté"),
            Error::NotInitialized => write!(f, "capteur non initialisé (appeler init())"),
            Error::UnsupportedRegister(r, d) => {
                write!(f, "registre {r:?} non disponible sur le {d:?}")
            }
        }
    }
}

impl std::error::Error for Error {
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Error::I2c(e) => Some(e),
            _ => None,
        }
    }
}

impl From<rppal::i2c::Error> for Error {
    fn from(e: rppal::i2c::Error) -> Self {
        Error::I2c(e)
    }
}

pub type Result<T> = std::result::Result<T, Error>;

/// Adresses de registres.
///
/// Les noms sont ceux des descriptions de registres des datasheets.
/// Les sous-modules `lps331ap`, `lps25h` et `lps22df` contiennent les adresses
/// propres à chaque capteur ; pour un accès indépendant du capteur, utiliser
/// l'énumération [`Register`].
pub mod regs {
    pub const REF_P_XL: u8 = 0x08;

    pub const IF_CTRL: u8 = 0x0E; // 22DF

    pub const WHO_AM_I: u8 = 0x0F;

    pub const RES_CONF: u8 = 0x10;

    pub const FIFO_WTM: u8 = 0x15; // 22DF

    pub const I3C_IF_CTRL_ADD: u8 = 0x19; // 22DF

    pub const FIFO_STATUS1: u8 = 0x25; // 22DF
    pub const FIFO_STATUS2: u8 = 0x26; // 22DF
    pub const STATUS_REG: u8 = 0x27;

    pub const PRESS_OUT_XL: u8 = 0x28;
    pub const PRESS_OUT_L: u8 = 0x29;
    pub const PRESS_OUT_H: u8 = 0x2A;

    pub const TEMP_OUT_L: u8 = 0x2B;
    pub const TEMP_OUT_H: u8 = 0x2C;

    pub const FIFO_STATUS: u8 = 0x2F; // 25H

    pub const AMP_CTRL: u8 = 0x30; // 331AP

    pub const DELTA_PRESS_XL: u8 = 0x3C; // 331AP
    pub const DELTA_PRESS_L: u8 = 0x3D; // 331AP
    pub const DELTA_PRESS_H: u8 = 0x3E; // 331AP

    pub const FIFO_DATA_OUT_PRESS_XL: u8 = 0x78; // 22DF
    pub const FIFO_DATA_OUT_PRESS_L: u8 = 0x79; // 22DF
    pub const FIFO_DATA_OUT_PRESS_H: u8 = 0x7A; // 22DF

    pub mod lps331ap {
        pub const REF_P_L: u8 = 0x09;
        pub const REF_P_H: u8 = 0x0A;
        pub const CTRL_REG1: u8 = 0x20;
        pub const CTRL_REG2: u8 = 0x21;
        pub const CTRL_REG3: u8 = 0x22;
        pub const INTERRUPT_CFG: u8 = 0x23;
        pub const INT_SOURCE: u8 = 0x24;
        pub const THS_P_L: u8 = 0x25;
        pub const THS_P_H: u8 = 0x26;
    }

    pub mod lps25h {
        pub const REF_P_L: u8 = 0x09;
        pub const REF_P_H: u8 = 0x0A;
        pub const CTRL_REG1: u8 = 0x20;
        pub const CTRL_REG2: u8 = 0x21;
        pub const CTRL_REG3: u8 = 0x22;
        pub const CTRL_REG4: u8 = 0x23;
        pub const INTERRUPT_CFG: u8 = 0x24;
        pub const INT_SOURCE: u8 = 0x25;
        pub const FIFO_CTRL: u8 = 0x2E;
        pub const THS_P_L: u8 = 0x30;
        pub const THS_P_H: u8 = 0x31;
        pub const RPDS_L: u8 = 0x39;
        pub const RPDS_H: u8 = 0x3A;
    }

    pub mod lps22df {
        pub const INTERRUPT_CFG: u8 = 0x0B;
        pub const THS_P_L: u8 = 0x0C;
        pub const THS_P_H: u8 = 0x0D;
        pub const CTRL_REG1: u8 = 0x10;
        pub const CTRL_REG2: u8 = 0x11;
        pub const CTRL_REG3: u8 = 0x12;
        pub const CTRL_REG4: u8 = 0x13;
        pub const FIFO_CTRL: u8 = 0x14;
        pub const REF_P_L: u8 = 0x16;
        pub const REF_P_H: u8 = 0x17;
        pub const RPDS_L: u8 = 0x1A;
        pub const RPDS_H: u8 = 0x1B;
        pub const INT_SOURCE: u8 = 0x24;
    }
}

/// Registres dont l'adresse dépend du type de capteur.
///
/// Remplace les « adresses factices » négatives de la librairie C++ :
/// l'adresse réelle est résolue selon le capteur détecté.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Register {
    RefPL,
    RefPH,
    CtrlReg1,
    CtrlReg2,
    CtrlReg3,
    CtrlReg4,
    InterruptCfg,
    IntSource,
    FifoCtrl,
    ThsPL,
    ThsPH,
    RpdsL,
    RpdsH,
}

impl Register {
    /// Adresse réelle du registre pour le capteur donné, ou `None` si le
    /// capteur ne possède pas ce registre.
    pub fn address(self, device: DeviceType) -> Option<u8> {
        use Register::*;
        match device {
            DeviceType::Lps25h => {
                use regs::lps25h as r;
                Some(match self {
                    RefPL => r::REF_P_L,
                    RefPH => r::REF_P_H,
                    CtrlReg1 => r::CTRL_REG1,
                    CtrlReg2 => r::CTRL_REG2,
                    CtrlReg3 => r::CTRL_REG3,
                    CtrlReg4 => r::CTRL_REG4,
                    InterruptCfg => r::INTERRUPT_CFG,
                    IntSource => r::INT_SOURCE,
                    FifoCtrl => r::FIFO_CTRL,
                    ThsPL => r::THS_P_L,
                    ThsPH => r::THS_P_H,
                    RpdsL => r::RPDS_L,
                    RpdsH => r::RPDS_H,
                })
            }
            DeviceType::Lps331ap => {
                use regs::lps331ap as r;
                match self {
                    RefPL => Some(r::REF_P_L),
                    RefPH => Some(r::REF_P_H),
                    CtrlReg1 => Some(r::CTRL_REG1),
                    CtrlReg2 => Some(r::CTRL_REG2),
                    CtrlReg3 => Some(r::CTRL_REG3),
                    InterruptCfg => Some(r::INTERRUPT_CFG),
                    IntSource => Some(r::INT_SOURCE),
                    ThsPL => Some(r::THS_P_L),
                    ThsPH => Some(r::THS_P_H),
                    CtrlReg4 | FifoCtrl | RpdsL | RpdsH => None,
                }
            }
            DeviceType::Lps22df => {
                use regs::lps22df as r;
                Some(match self {
                    RefPL => r::REF_P_L,
                    RefPH => r::REF_P_H,
                    CtrlReg1 => r::CTRL_REG1,
                    CtrlReg2 => r::CTRL_REG2,
                    CtrlReg3 => r::CTRL_REG3,
                    CtrlReg4 => r::CTRL_REG4,
                    InterruptCfg => r::INTERRUPT_CFG,
                    IntSource => r::INT_SOURCE,
                    FifoCtrl => r::FIFO_CTRL,
                    ThsPL => r::THS_P_L,
                    ThsPH => r::THS_P_H,
                    RpdsL => r::RPDS_L,
                    RpdsH => r::RPDS_H,
                })
            }
        }
    }
}

/// Pilote de capteur de pression LPS.
pub struct Lps {
    i2c: I2c,
    device: Option<DeviceType>,
    address: u8,
}

impl Lps {
    /// Ouvre le bus I2C par défaut du Raspberry Pi (`/dev/i2c-1`).
    pub fn new() -> Result<Self> {
        Ok(Self::from_i2c(I2c::new()?))
    }

    /// Ouvre le bus I2C `/dev/i2c-<bus>`.
    pub fn with_bus(bus: u8) -> Result<Self> {
        Ok(Self::from_i2c(I2c::with_bus(bus)?))
    }

    /// Utilise une instance `I2c` déjà ouverte.
    pub fn from_i2c(i2c: I2c) -> Self {
        Self {
            i2c,
            device: None,
            // Les cartes Pololu tirent SA0 à l'état haut : c'est l'hypothèse par défaut.
            address: SA0_HIGH_ADDRESS,
        }
    }

    /// Rend l'instance `I2c` sous-jacente.
    pub fn release(self) -> I2c {
        self.i2c
    }

    /// Détecte (ou impose) le type de capteur et l'adresse I2C.
    ///
    /// `device = None` détecte automatiquement le type de capteur.
    pub fn init(&mut self, device: Option<DeviceType>, sa0: Sa0) -> Result<DeviceType> {
        if matches!(sa0, Sa0::Auto | Sa0::High) {
            if let Some(d) = self.detect_device(SA0_HIGH_ADDRESS, device)? {
                return Ok(d);
            }
        }
        if matches!(sa0, Sa0::Auto | Sa0::Low) {
            if let Some(d) = self.detect_device(SA0_LOW_ADDRESS, device)? {
                return Ok(d);
            }
        }
        Err(Error::DeviceNotFound)
    }

    /// Type de capteur détecté par `init()`.
    pub fn device_type(&self) -> Option<DeviceType> {
        self.device
    }

    /// Adresse I2C (7 bits) utilisée.
    pub fn address(&self) -> u8 {
        self.address
    }

    /// Allume le capteur et active la mesure continue.
    pub fn enable_default(&mut self) -> Result<()> {
        match self.device()? {
            DeviceType::Lps22df => {
                // 0x18 = 0b00011000
                // ODR = 0011 (10 Hz pression & température) ; AVG = 000 (4 moyennes)
                self.write_reg(Register::CtrlReg1, 0x18)?;
                // 0x01 = 0b00000001
                // INT_H_L = 0 (INT actif haut) ; PP_OD = 0 (push-pull) ;
                // IF_ADD_INC = 1 (auto-incrément d'adresse activé)
                self.write_reg(Register::CtrlReg3, 0x01)
            }
            DeviceType::Lps25h => {
                // 0xB0 = 0b10110000
                // PD = 1 (mode actif) ; ODR = 011 (12,5 Hz pression & température)
                self.write_reg(Register::CtrlReg1, 0xB0)
            }
            DeviceType::Lps331ap => {
                // 0xE0 = 0b11100000
                // PD = 1 (mode actif) ; ODR = 110 (12,5 Hz pression & température)
                self.write_reg(Register::CtrlReg1, 0xE0)
            }
        }
    }

    /// Écrit un registre dont l'adresse dépend du capteur.
    pub fn write_reg(&mut self, reg: Register, value: u8) -> Result<()> {
        let addr = self.resolve(reg)?;
        self.write_reg_addr(addr, value)
    }

    /// Lit un registre dont l'adresse dépend du capteur.
    pub fn read_reg(&mut self, reg: Register) -> Result<u8> {
        let addr = self.resolve(reg)?;
        self.read_reg_addr(addr)
    }

    /// Écrit un registre à partir de son adresse brute (voir [`regs`]).
    pub fn write_reg_addr(&mut self, reg: u8, value: u8) -> Result<()> {
        self.select()?;
        self.i2c.write(&[reg, value])?;
        Ok(())
    }

    /// Lit un registre à partir de son adresse brute (voir [`regs`]).
    pub fn read_reg_addr(&mut self, reg: u8) -> Result<u8> {
        let mut buf = [0u8; 1];
        self.read_regs(reg, &mut buf)?;
        Ok(buf[0])
    }

    /// Pression en millibars (mbar) / hectopascals (hPa).
    pub fn read_pressure_millibars(&mut self) -> Result<f32> {
        Ok(self.read_pressure_raw()? as f32 / 4096.0)
    }

    /// Pression en pouces de mercure (inHg).
    pub fn read_pressure_inches_hg(&mut self) -> Result<f32> {
        Ok(self.read_pressure_raw()? as f32 / 138_706.5)
    }

    /// Sortie brute 24 bits (signée) du capteur de pression.
    pub fn read_pressure_raw(&mut self) -> Result<i32> {
        let reg = self.multi_byte_reg(regs::PRESS_OUT_XL)?;
        let mut buf = [0u8; 3];
        self.read_regs(reg, &mut buf)?;
        let [pxl, pl, ph] = buf;
        // Extension de signe à partir de l'octet de poids fort.
        Ok(((ph as i8 as i32) << 16) | ((pl as i32) << 8) | pxl as i32)
    }

    /// Température en degrés Celsius.
    pub fn read_temperature_c(&mut self) -> Result<f32> {
        let device = self.device()?;
        let raw = self.read_temperature_raw()? as f32;
        Ok(match device {
            DeviceType::Lps22df => raw / 100.0,
            DeviceType::Lps25h | DeviceType::Lps331ap => 42.5 + raw / 480.0,
        })
    }

    /// Température en degrés Fahrenheit.
    pub fn read_temperature_f(&mut self) -> Result<f32> {
        let device = self.device()?;
        let raw = self.read_temperature_raw()? as f32;
        Ok(match device {
            DeviceType::Lps22df => 32.0 + raw / 100.0 * 1.8,
            DeviceType::Lps25h | DeviceType::Lps331ap => 108.5 + raw / 480.0 * 1.8,
        })
    }

    /// Sortie brute 16 bits (signée) du capteur de température.
    pub fn read_temperature_raw(&mut self) -> Result<i16> {
        let reg = self.multi_byte_reg(regs::TEMP_OUT_L)?;
        let mut buf = [0u8; 2];
        self.read_regs(reg, &mut buf)?;
        Ok(i16::from_le_bytes(buf))
    }

    /// Convertit une pression (mbar) en altitude (mètres) selon le modèle
    /// d'atmosphère standard US 1976 (valable jusqu'à 11 km d'altitude).
    ///
    /// Avec un calage altimétrique (QNH) on obtient une altitude indiquée
    /// compensée ; avec 1013,25 mbar on obtient l'altitude-pression.
    pub fn pressure_to_altitude_meters(pressure_mbar: f32, altimeter_setting_mbar: f32) -> f32 {
        (1.0 - (pressure_mbar / altimeter_setting_mbar).powf(0.190263)) * 44_330.8
    }

    /// Convertit une pression (inHg) en altitude (pieds) ; voir
    /// [`Lps::pressure_to_altitude_meters`]. Calage standard : 29,9213 inHg.
    pub fn pressure_to_altitude_feet(pressure_inhg: f32, altimeter_setting_inhg: f32) -> f32 {
        (1.0 - (pressure_inhg / altimeter_setting_inhg).powf(0.190263)) * 145_442.0
    }

    // --- Méthodes privées -------------------------------------------------

    fn device(&self) -> Result<DeviceType> {
        self.device.ok_or(Error::NotInitialized)
    }

    fn resolve(&self, reg: Register) -> Result<u8> {
        let device = self.device()?;
        reg.address(device)
            .ok_or(Error::UnsupportedRegister(reg, device))
    }

    /// Adresse de départ d'une lecture multi-octets : les LPS25H et LPS331AP
    /// nécessitent le bit de poids fort pour activer l'auto-incrément.
    fn multi_byte_reg(&self, reg: u8) -> Result<u8> {
        Ok(match self.device()? {
            DeviceType::Lps25h | DeviceType::Lps331ap => reg | AUTO_INCREMENT,
            DeviceType::Lps22df => reg,
        })
    }

    fn select(&mut self) -> Result<()> {
        self.i2c.set_slave_address(self.address as u16)?;
        Ok(())
    }

    /// Écrit l'adresse de registre puis lit `buf.len()` octets (start répété).
    fn read_regs(&mut self, reg: u8, buf: &mut [u8]) -> Result<()> {
        self.select()?;
        self.i2c.write_read(&[reg], buf)?;
        Ok(())
    }

    fn detect_device(
        &mut self,
        address: u8,
        wanted: Option<DeviceType>,
    ) -> Result<Option<DeviceType>> {
        self.address = address;
        let Some(id) = self.test_who_am_i()? else {
            return Ok(None);
        };
        let found = match id {
            LPS22DF_WHO_ID => DeviceType::Lps22df,
            LPS25H_WHO_ID => DeviceType::Lps25h,
            LPS331AP_WHO_ID => DeviceType::Lps331ap,
            _ => return Ok(None),
        };
        if wanted.is_some_and(|w| w != found) {
            return Ok(None);
        }
        self.device = Some(found);
        Ok(Some(found))
    }

    /// Lit WHO_AM_I ; `None` si le capteur ne répond pas (NACK).
    fn test_who_am_i(&mut self) -> Result<Option<u8>> {
        self.select()?;
        let mut buf = [0u8; 1];
        match self.i2c.write_read(&[regs::WHO_AM_I], &mut buf) {
            Ok(()) => Ok(Some(buf[0])),
            // Absence d'acquittement à cette adresse : pas de capteur.
            Err(rppal::i2c::Error::Io(_)) => Ok(None),
            Err(e) => Err(e.into()),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn altitude_at_reference_is_zero() {
        assert!(Lps::pressure_to_altitude_meters(1013.25, 1013.25).abs() < 1e-3);
        assert!(Lps::pressure_to_altitude_feet(29.9213, 29.9213).abs() < 1e-3);
    }

    #[test]
    fn altitude_decreasing_pressure() {
        let h = Lps::pressure_to_altitude_meters(899.0, 1013.25);
        assert!((h - 1000.0).abs() < 10.0, "{h}");
    }

    #[test]
    fn register_translation() {
        assert_eq!(Register::CtrlReg1.address(DeviceType::Lps22df), Some(0x10));
        assert_eq!(Register::CtrlReg1.address(DeviceType::Lps25h), Some(0x20));
        assert_eq!(Register::FifoCtrl.address(DeviceType::Lps331ap), None);
        assert_eq!(Register::IntSource.address(DeviceType::Lps25h), Some(0x25));
    }
}
