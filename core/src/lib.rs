//! Núcleo de reconstrucción 3D de ESCANER-3D.
//!
//! - [`tsdf`]: fusión volumétrica TSDF dispersa (bloques 8³) de mapas de profundidad LiDAR.
//! - [`surface_nets`]: extracción de malla desde el TSDF (Surface Nets, paralelo).
//! - [`mesh`]: malla, suavizado Taubin, normales y exportación PLY/OBJ.
//! - [`pointcloud`]: nube de puntos, voxelizado, filtro estadístico, normales PCA,
//!   exportación PLY e inicialización de Gaussian Splatting (formato 3DGS).
//! - [`ffi`]: API C para Swift/iOS.
//!
//! Convención de cámara: OpenCV (x derecha, y abajo, z hacia delante).
//! Las poses de ARKit (y arriba, z hacia atrás) se convierten en Swift.

pub mod acabado;
pub mod ajuste_conjunto;
pub mod ajuste_ffi;
pub mod alinear_fotos;
pub mod atlas;
pub mod bordes;
pub mod camera;
pub mod cierre;
pub mod cierre_ffi;
pub mod capas;
pub mod caras;
pub mod caras_lidar;
pub mod colmap;
pub mod colocar;
#[cfg(feature = "densa")]
pub mod densa;
pub mod depth_prep;
pub mod elementos;
pub mod figura;
pub mod foto_capas;
pub mod fit_model;
pub mod geodesy;
pub mod georef;
pub mod global_reg;
pub mod glb;
pub mod grabacion;
pub mod huecos;
pub mod icp;
pub mod las;
pub mod limpieza;
pub mod edit;
pub mod ffi;
pub mod linalg;
pub mod markers;
pub mod mesh;
pub mod pose_refine;
pub mod posegraph;
pub mod que_falta;
pub mod raycast;
pub mod precision_ffi;
pub mod preview;
pub mod preview_ffi;
pub mod preview_groups;
pub mod project_fuse;
pub mod multivista;
pub mod montar;
pub mod notas;
pub mod odometria;
pub mod compacto;
pub mod html;
pub mod escena_html;
pub mod esfera;
pub mod panorama;
pub mod object;
pub mod plane_check;
pub mod planos;
pub mod pointcloud;
pub mod recorte;
pub mod rectas;
pub mod relieve;
pub mod simplificar;
pub mod spatial;
#[cfg(feature = "splat")]
pub mod splat;
#[cfg(feature = "splat")]
pub mod splat_geometry;
#[cfg(feature = "splat")]
pub mod zonas_error;
pub mod splat_merge;
pub mod splat_ply;
pub mod surface_nets;
pub mod textura;
pub mod textura_ffi;
pub mod tsdf;
pub mod tsdf_compacto;
pub mod unmeasured;
pub mod version_final;
