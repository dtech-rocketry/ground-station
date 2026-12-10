use esp_idf_svc::eventloop::EspSystemEventLoop;
use esp_idf_svc::hal::modem::Modem;

use esp_idf_svc::nvs::EspDefaultNvsPartition;
use esp_idf_svc::wifi::{AccessPointConfiguration, AuthMethod, BlockingWifi, Configuration, EspWifi};

pub const AP_SSID: &str = "RocketGS";
pub const AP_PASSWORD: &str = "launchpad1";
pub const AP_CHANNEL: u8 = 6;

/// Brings up the ESP32S3 as its own Wi-Fi access point. The ground station
/// creates the network; your computer joins it. Returns the running
/// `BlockingWifi` - keep it alive for the lifetime of the program (dropping
/// it tears the AP down).
pub fn start_access_point(
    modem: Modem<'static>,
    sysloop: EspSystemEventLoop,
    nvs: EspDefaultNvsPartition,
) -> anyhow::Result<BlockingWifi<EspWifi<'static>>> {
    let esp_wifi = EspWifi::new(modem, sysloop.clone(), Some(nvs))?;
    let mut wifi = BlockingWifi::wrap(esp_wifi, sysloop)?;

    wifi.set_configuration(&Configuration::AccessPoint(AccessPointConfiguration {
        ssid: AP_SSID.try_into().unwrap(),
        password: AP_PASSWORD.try_into().unwrap(),
        channel: AP_CHANNEL,
        auth_method: AuthMethod::WPA2Personal,
        max_connections: 4,
        ..Default::default()
    }))?;

    wifi.start()?;
    wifi.wait_netif_up()?;

    log::info!(
        "Wi-Fi AP '{}' up, ground station reachable at 192.168.71.1:{}",
        AP_SSID,
        crate::tcp_server::PORT
    );

    Ok(wifi)
}
