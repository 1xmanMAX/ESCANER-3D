//! API compatible con `rrfd` de Brush, sin diálogos: toda selección interactiva devuelve error.

use std::path::PathBuf;
use thiserror::Error;
use tokio::io::AsyncRead;

#[derive(Debug, Error)]
pub enum PickFileError {
    #[error("No file was selected")]
    NoFileSelected,
    #[error("No directory was selected")]
    NoDirectorySelected,
    #[error("IO error while saving file.")]
    IoError(#[from] std::io::Error),
}

pub struct PickedFile<R: AsyncRead + Unpin> {
    pub name: String,
    pub reader: R,
}

pub async fn pick_file() -> Result<PickedFile<tokio::io::Empty>, PickFileError> {
    Err(PickFileError::NoFileSelected)
}

pub async fn pick_directory() -> Result<PathBuf, PickFileError> {
    Err(PickFileError::NoDirectorySelected)
}

pub async fn save_file(_default_name: &str, _data: Vec<u8>) -> Result<(), PickFileError> {
    Err(PickFileError::NoFileSelected)
}
