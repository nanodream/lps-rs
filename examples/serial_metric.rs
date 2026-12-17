//! Équivalent de l'exemple Arduino `SerialMetric`.

use std::{thread, time::Duration};

use lps::{Lps, Sa0};

fn main() -> Result<(), lps::Error> {
    let mut ps = Lps::new()?;

    let device = ps
        .init(None, Sa0::Auto)
        .inspect_err(|_| eprintln!("Impossible de détecter le capteur de pression !"))?;
    println!("Capteur détecté : {device:?} à l'adresse 0x{:02X}", ps.address());

    ps.enable_default()?;

    loop {
        let pressure = ps.read_pressure_millibars()?;
        let altitude = Lps::pressure_to_altitude_meters(pressure, 1013.25);
        let temperature = ps.read_temperature_c()?;

        println!("p: {pressure:.2} mbar\ta: {altitude:.2} m\tt: {temperature:.2} deg C");

        thread::sleep(Duration::from_millis(100));
    }
}
