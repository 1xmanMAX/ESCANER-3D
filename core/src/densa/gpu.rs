//! Lo que corre en la GPU: planos de una foto, a una escala, con `plano.wgsl`. Mismo código para Metal y Vulkan.

use super::Relativa;
use bytemuck::{Pod, Zeroable};
use wgpu::*;

#[repr(C)]
#[derive(Clone, Copy, Pod, Zeroable)]
pub struct Par {
    pub w: u32, pub h: u32, pub nv: u32, pub y0: u32,
    pub color: u32, pub vuelta: u32, pub modo: u32, pub semilla: u32,
    pub cerca: f32, pub lejos: f32, pub paso: f32, pub ruido: f32,
    pub k: [f32; 4],
    pub pw: u32, pub ph: u32, pub peso_previo: f32, pub peso_geo: f32,
    pub mejores: u32, pub dw: u32, pub dh: u32, pub libre: f32,
    pub peso_liso: f32, pub cerca1: f32, pub lejos1: f32, pub peso_guia: f32,
    pub sigma_guia: f32, pub textura: f32, pub creible: f32, pub falta: f32,
    pub seguir: f32, pub nada: [f32; 3],
}

pub struct Gpu {
    dev: Device,
    cola: Queue,
    inicia: ComputePipeline,
    propaga: ComputePipeline,
    acaba: ComputePipeline,
    forma: BindGroupLayout,
    lee: Sampler,
    pub nombre: String,
}

/// Fotos de una escala, y las profundidades de la vuelta anterior.
pub struct Capas {
    fotos: Texture,
    profs: Texture,
    pub w: u32,
    pub h: u32,
}

/// Lo que hace falta para medir una foto; vale para todas las de una escala.
pub struct Banco {
    planos: Buffer,
    costes: Buffer,
    cams: Buffer,
    previos: Buffer,
    guias: Buffer,
    par: Buffer,
    /// Por donde salen los resultados, a trozos: a 3 MP, 8 MB en vez de 58.
    salida: Buffer,
    grupo: BindGroup,
}

/// Píxeles por envío: en el iPhone un envío largo bloquea la pantalla y el sistema lo corta.
const TROZO: u32 = 400_000;

impl Gpu {
    pub fn nueva() -> Result<Self, String> {
        let ins = Instance::new(InstanceDescriptor::new_without_display_handle());
        let ad = pollster::block_on(ins.request_adapter(&RequestAdapterOptions { power_preference: PowerPreference::HighPerformance, ..Default::default() })).map_err(|e| format!("sin GPU: {e}"))?;
        let nombre = ad.get_info().name;
        let (dev, cola) = pollster::block_on(ad.request_device(&DeviceDescriptor { required_limits: ad.limits(), ..Default::default() })).map_err(|e| e.to_string())?;
        let m = dev.create_shader_module(ShaderModuleDescriptor { label: Some("plano"), source: ShaderSource::Wgsl(include_str!("plano.wgsl").into()) });
        let bufer = |b, ty| BindGroupLayoutEntry { binding: b, visibility: ShaderStages::COMPUTE, ty: BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None }, count: None };
        let capas = |b, sample_type| BindGroupLayoutEntry { binding: b, visibility: ShaderStages::COMPUTE, ty: BindingType::Texture { sample_type, view_dimension: TextureViewDimension::D2Array, multisampled: false }, count: None };
        let (lee, escribe) = (BufferBindingType::Storage { read_only: true }, BufferBindingType::Storage { read_only: false });
        let forma = dev.create_bind_group_layout(&BindGroupLayoutDescriptor { label: None, entries: &[
            bufer(0, BufferBindingType::Uniform), bufer(1, lee), capas(2, TextureSampleType::Float { filterable: true }),
            BindGroupLayoutEntry { binding: 3, visibility: ShaderStages::COMPUTE, ty: BindingType::Sampler(SamplerBindingType::Filtering), count: None },
            capas(4, TextureSampleType::Uint), bufer(5, escribe), bufer(6, escribe), bufer(7, lee), bufer(8, lee),
        ] });
        let pl = dev.create_pipeline_layout(&PipelineLayoutDescriptor { label: None, bind_group_layouts: &[Some(&forma)], ..Default::default() });
        let tubo = |e| dev.create_compute_pipeline(&ComputePipelineDescriptor { label: Some(e), layout: Some(&pl), module: &m, entry_point: Some(e), compilation_options: Default::default(), cache: None });
        let (inicia, propaga, acaba) = (tubo("inicia"), tubo("propaga"), tubo("acaba"));
        let lee = dev.create_sampler(&SamplerDescriptor { mag_filter: FilterMode::Linear, min_filter: FilterMode::Linear, ..Default::default() });
        Ok(Self { dev, cola, inicia, propaga, acaba, forma, lee, nombre })
    }

    fn capas_de(&self, w: u32, h: u32, n: usize, format: TextureFormat) -> Texture {
        self.dev.create_texture(&TextureDescriptor {
            label: None, size: Extent3d { width: w, height: h, depth_or_array_layers: n as u32 }, mip_level_count: 1, sample_count: 1, dimension: TextureDimension::D2,
            format, usage: TextureUsages::TEXTURE_BINDING | TextureUsages::COPY_DST, view_formats: &[],
        })
    }

    fn sube(&self, t: &Texture, capa: usize, w: u32, h: u32, datos: &[u8]) {
        self.cola.write_texture(TexelCopyTextureInfo { texture: t, mip_level: 0, origin: Origin3d { x: 0, y: 0, z: capa as u32 }, aspect: TextureAspect::All }, datos,
            TexelCopyBufferLayout { offset: 0, bytes_per_row: Some(datos.len() as u32 / h), rows_per_image: Some(h) }, Extent3d { width: w, height: h, depth_or_array_layers: 1 });
    }

    /// `profs`: (ancho, alto, una por foto) en 16 bits, uniforme en 1/z; vacío si aún no hay.
    pub fn capas(&self, w: usize, h: usize, fotos: &[&[u8]], profs: Option<(usize, usize, &[Vec<u16>])>) -> Capas {
        let (w, h) = (w as u32, h as u32);
        // Con una sola capa la vista no sería de tipo matriz.
        let f = self.capas_de(w, h, fotos.len().max(2), TextureFormat::R8Unorm);
        fotos.iter().enumerate().for_each(|(i, g)| self.sube(&f, i, w, h, g));
        let p = match profs {
            Some((a, b, z)) => {
                let t = self.capas_de(a as u32, b as u32, z.len().max(2), TextureFormat::R16Uint);
                z.iter().enumerate().for_each(|(i, z)| self.sube(&t, i, a as u32, b as u32, bytemuck::cast_slice(z)));
                t
            }
            None => self.capas_de(1, 1, 2, TextureFormat::R16Uint),
        };
        self.cola.submit([]);
        Capas { fotos: f, profs: p, w, h }
    }

    /// `previos`: cuántos planos previos trae como mucho una foto; `guia`: si traerá los de la guía; `cams`: cuántas cámaras, contándola a ella.
    pub fn banco(&self, capas: &Capas, previos: usize, guia: bool, cams: usize) -> Banco {
        let n = capas.w as u64 * capas.h as u64;
        let crea = |t: u64, usage| self.dev.create_buffer(&BufferDescriptor { label: None, size: t, usage, mapped_at_creation: false });
        let (medida, dato) = (BufferUsages::STORAGE | BufferUsages::COPY_SRC, BufferUsages::STORAGE | BufferUsages::COPY_DST);
        let (planos, costes) = (crea(16 * n, medida), crea(4 * n, medida));
        let (cams, previos) = (crea((cams * size_of::<Relativa>()) as u64, dato), crea(16 * previos.max(1) as u64, dato));
        let guias = crea(if guia { previos.size() } else { 16 }, dato);
        let par = crea(size_of::<Par>() as u64, BufferUsages::UNIFORM | BufferUsages::COPY_DST);
        let salida = crea(20 * n.min(TROZO as u64), BufferUsages::MAP_READ | BufferUsages::COPY_DST);
        let matriz = |t: &Texture| t.create_view(&TextureViewDescriptor { dimension: Some(TextureViewDimension::D2Array), ..Default::default() });
        let (vf, vp) = (matriz(&capas.fotos), matriz(&capas.profs));
        let grupo = self.dev.create_bind_group(&BindGroupDescriptor { label: None, layout: &self.forma, entries: &[
            BindGroupEntry { binding: 0, resource: par.as_entire_binding() }, BindGroupEntry { binding: 1, resource: cams.as_entire_binding() },
            BindGroupEntry { binding: 2, resource: BindingResource::TextureView(&vf) }, BindGroupEntry { binding: 3, resource: BindingResource::Sampler(&self.lee) },
            BindGroupEntry { binding: 4, resource: BindingResource::TextureView(&vp) }, BindGroupEntry { binding: 5, resource: planos.as_entire_binding() },
            BindGroupEntry { binding: 6, resource: costes.as_entire_binding() }, BindGroupEntry { binding: 7, resource: previos.as_entire_binding() },
            BindGroupEntry { binding: 8, resource: guias.as_entire_binding() },
        ] });
        Banco { planos, costes, cams, previos, guias, par, salida, grupo }
    }

    /// Planos (normal, z) y coste de una foto, entregados por trozos seguidos. La última cámara de `cams` es ella misma.
    #[allow(clippy::too_many_arguments)]
    pub fn mide(&self, capas: &Capas, b: &Banco, cams: &[Relativa], previos: Option<&[[f32; 4]]>, guias: Option<&[[f32; 4]]>, par: Par, vueltas: u32, recoge: &mut dyn FnMut(&[[f32; 4]], &[f32])) {
        self.cola.write_buffer(&b.cams, 0, bytemuck::cast_slice(cams));
        if let Some(p) = previos { self.cola.write_buffer(&b.previos, 0, bytemuck::cast_slice(p)) }
        if let Some(p) = guias { self.cola.write_buffer(&b.guias, 0, bytemuck::cast_slice(p)) }
        let filas = (TROZO / capas.w).div_ceil(8) * 8;
        let pasa = |tubo: &ComputePipeline, ancho: u32, color: u32, vuelta: u32| {
            for y0 in (0..capas.h).step_by(filas as usize) {
                // Cada escritura va delante del envío que la sigue: basta un búfer.
                self.cola.write_buffer(&b.par, 0, bytemuck::bytes_of(&Par { w: capas.w, h: capas.h, y0, color, vuelta, ..par }));
                let mut e = self.dev.create_command_encoder(&Default::default());
                {
                    let mut p = e.begin_compute_pass(&Default::default());
                    p.set_pipeline(tubo);
                    p.set_bind_group(0, &b.grupo, &[]);
                    p.dispatch_workgroups(ancho.div_ceil(8), filas.min(capas.h - y0).div_ceil(8), 1);
                }
                self.cola.submit([e.finish()]);
            }
        };
        pasa(&self.inicia, capas.w, 0, 0);
        for v in 0..vueltas {
            (0..2).for_each(|c| pasa(&self.propaga, capas.w.div_ceil(2), c, v));
        }
        if par.peso_guia > 0.0 || par.modo & 8 != 0 || par.seguir > 0.0 { pasa(&self.acaba, capas.w, 0, 0) }
        let (n, cabe) = (capas.w as u64 * capas.h as u64, b.salida.size() / 20);
        for i in (0..n).step_by(cabe as usize) {
            let t = cabe.min(n - i);
            let mut e = self.dev.create_command_encoder(&Default::default());
            e.copy_buffer_to_buffer(&b.planos, 16 * i, &b.salida, 0, 16 * t);
            e.copy_buffer_to_buffer(&b.costes, 4 * i, &b.salida, 16 * t, 4 * t);
            self.cola.submit([e.finish()]);
            b.salida.slice(..20 * t).map_async(MapMode::Read, |_| {});
            self.dev.poll(PollType::wait_indefinitely()).ok();
            {
                let x = b.salida.slice(..20 * t).get_mapped_range().expect("lectura de la GPU");
                let (p, c) = x.split_at(16 * t as usize);
                recoge(bytemuck::cast_slice(p), bytemuck::cast_slice(c));
            }
            b.salida.unmap();
        }
    }
}
