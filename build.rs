use image::{imageops, ExtendedColorType, Rgba, RgbaImage};
use std::{env, fs::File, path::PathBuf};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let source = "assets/rust-logo.png";
    println!("cargo:rerun-if-changed={source}");

    let logo = image::open(source)?.resize(180, 180, imageops::FilterType::Lanczos3);
    let mut background = RgbaImage::from_pixel(logo.width(), logo.height(), Rgba([255; 4]));
    imageops::overlay(&mut background, &logo.to_rgba8(), 0, 0);
    let mut grayscale = image::DynamicImage::ImageRgba8(background).to_luma8();
    for pixel in grayscale.pixels_mut() {
        pixel.0[0] = if pixel.0[0] < 128 { 0 } else { 255 };
    }

    let output =
        PathBuf::from(env::var_os("OUT_DIR").ok_or("OUT_DIR is not set")?).join("rust-logo.bmp");
    let mut file = File::create(output)?;
    image::codecs::bmp::BmpEncoder::new(&mut file).encode(
        grayscale.as_raw(),
        grayscale.width(),
        grayscale.height(),
        ExtendedColorType::L8,
    )?;
    Ok(())
}
