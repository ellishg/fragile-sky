use thiserror_no_std::Error;

#[derive(Error, Debug)]
pub(crate) enum MyError {
    #[error("Failed to spawn task: {0:?}")]
    SpawnError(#[from] embassy_executor::SpawnError),
    #[error("Invalid UTF-8: {0:?}")]
    Utf8Error(#[from] core::str::Utf8Error),
    #[error("SPI device error: {0:?}")]
    SpiDeviceError(#[from] embedded_hal_bus::spi::DeviceError<esp_hal::spi::Error, !>),
    #[error("I2C configuration error: {0:?}")]
    I2CMasterConfigError(#[from] esp_hal::i2c::master::ConfigError),
    #[error("I2C error: {0:?}")]
    I2CMasterError(#[from] esp_hal::i2c::master::Error),
    #[error("SPI configuration error: {0:?}")]
    SpiConfigError(#[from] esp_hal::spi::master::ConfigError),
    #[error("Wi-Fi error: {0:?}")]
    WifiError(#[from] esp_radio::wifi::WifiError),
    #[error("HTTP error: {0:?}")]
    ReqwlessError(#[from] reqwless::Error),
    #[error(transparent)]
    Other(#[from] anyhow::Error),
}

impl From<!> for MyError {
    fn from(value: !) -> Self {
        match value {}
    }
}

pub(crate) type Result<T> = core::result::Result<T, MyError>;
