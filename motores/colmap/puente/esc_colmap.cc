// Puente en C con COLMAP. El orden y las reglas son los de core/src/colocar/ffi.rs, para que la comparación sea limpia.
#include "esc_colmap.h"

#include "colmap/controllers/feature_matching_utils.h"
#include "colmap/controllers/global_pipeline.h"
#include "colmap/controllers/incremental_pipeline.h"
#include "colmap/feature/sift.h"
#include "colmap/scene/database_sqlite.h"
#include "colmap/scene/reconstruction_manager.h"

#include <Eigen/Geometry>
#include <glog/logging.h>
#include <atomic>
#include <chrono>
#include <cstring>
#include <fstream>
#include <map>
#include <thread>

#define STBI_ONLY_JPEG
#define STBI_NO_STDIO
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

namespace {
namespace fs = std::filesystem;
using Bytes = std::vector<uint8_t>;
using Reloj = std::chrono::steady_clock;

struct Cancelado {};
float segundos(Reloj::time_point t) { return std::chrono::duration<float>(Reloj::now() - t).count(); }

// Focal en píxeles por su equivalente en 35 mm (EXIF 0xA405); 0 si no la trae.
double focal_exif(const Bytes& b, double lado) {
    for (size_t i = 2; i + 4 <= b.size() && b[i] == 0xFF;) {
        uint8_t m = b[i + 1]; size_t n = b[i + 2] << 8 | b[i + 3];
        if (m == 0xDA || n < 2 || i + 2 + n > b.size()) return 0;
        const uint8_t* s = &b[i] + 4; size_t l = n - 2; i += 2 + n;
        if (m != 0xE1 || l < 14 || memcmp(s, "Exif\0\0", 6)) continue;
        const uint8_t* t = s + 6; l -= 6; bool men = t[0] == 'I';
        auto lee = [&](size_t o, int k) -> size_t { if (o + k > l) return 0; size_t v = 0; for (int j = 0; j < k; j++) v |= size_t(t[o + j]) << 8 * (men ? j : k - 1 - j); return v; };
        auto busca = [&](size_t d, size_t e) -> size_t { for (size_t k = 0, c = lee(d, 2); k < c; k++) if (lee(d + 2 + 12 * k, 2) == e) return d + 2 + 12 * k + 8; return 0; };
        size_t a = busca(lee(4, 4), 0x8769); if (!a) return 0;
        size_t c = busca(lee(a, 4), 0xA405); double mm = c ? double(lee(c, 2)) : 0;
        return mm > 5 ? mm / (0.8 * 43.267) * lado : 0;  // va por la diagonal; en 4:3 el lado mayor es 0,8 de ella
    }
    return 0;
}

struct Foto { int w = 0, h = 0; double focal = 0; colmap::FeatureKeypoints k; colmap::FeatureDescriptors d; };

double mediana(std::vector<double> v) { std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end()); return v[v.size() / 2]; }

void escribe(const fs::path& p, const std::string& t) {
    fs::path q = p; q += ".tmp"; { std::ofstream f(q, std::ios::binary); f << t; if (!f.flush()) throw std::runtime_error("no se puede escribir " + p.filename().string()); }
    fs::rename(q, p);
}

EscColmapInforme trabaja(const fs::path& d, int metodo, double focal, int lado, int hilos, const std::function<bool(float)>& sigue) {
    EscColmapInforme r{}; auto t0 = Reloj::now();
    std::vector<fs::path> f;
    for (auto& e : fs::directory_iterator(d / "images")) { std::string x = e.path().extension().string(); for (auto& c : x) c = char(tolower(c)); if (x == ".jpg" || x == ".jpeg") f.push_back(e.path()); }
    std::sort(f.begin(), f.end()); size_t n = f.size(); r.fotos = uint32_t(n);
    if (n < 3) throw std::runtime_error("hacen falta al menos 3 fotos");

    // 1. Puntos SIFT (VLFeat, CPU).
    std::vector<Foto> fotos(n); std::atomic<size_t> sig{0}, hechas{0}; std::atomic<bool> para{false}; std::vector<std::thread> hs; std::exception_ptr mal; std::mutex cerrojo;
    for (int h = 0; h < std::min<int>(hilos, int(n)); h++) hs.emplace_back([&] {
        try {
            colmap::FeatureExtractionOptions o; o.use_gpu = false; o.num_threads = 1; auto ex = colmap::CreateSiftFeatureExtractor(o);
            for (size_t i; !para && (i = sig++) < n;) {
                std::ifstream in(f[i], std::ios::binary); Bytes b((std::istreambuf_iterator<char>(in)), {}); int w, h, c;
                std::unique_ptr<uint8_t, void (*)(void*)> v(stbi_load_from_memory(b.data(), int(b.size()), &w, &h, &c, 1), stbi_image_free);
                if (v) {
                    int p = (std::max(w, h) + lado - 1) / lado, gw = w / p, gh = h / p; colmap::Bitmap g(gw, gh, false); auto& q = g.RowMajorData();
                    for (int y = 0; y < gh; y++) for (int x = 0; x < gw; x++) { uint32_t s = 0; for (int e = 0; e < p; e++) for (int a = 0; a < p; a++) s += v.get()[size_t(y * p + e) * w + x * p + a]; q[size_t(y) * gw + x] = uint8_t((s + p * p / 2) / (p * p)); }
                    v.reset(); Foto& z = fotos[i];
                    if (ex->Extract(g, &z.k, &z.d)) { z.w = w; z.h = h; z.focal = focal_exif(b, std::max(w, h)); for (auto& k : z.k) k.Rescale(float(p), float(p)); }
                }
                if (!sigue(0.3f * float(++hechas) / float(n))) para = true;
            }
        } catch (...) { std::lock_guard<std::mutex> l(cerrojo); mal = std::current_exception(); para = true; }
    });
    for (auto& h : hs) h.join();
    if (mal) std::rethrow_exception(mal);
    if (para) throw Cancelado();
    std::map<std::pair<int, int>, int> veces; for (auto& z : fotos) if (z.w) veces[{z.w, z.h}]++;
    if (veces.empty()) throw std::runtime_error("no se ha podido leer ninguna foto");
    auto [w, h] = std::max_element(veces.begin(), veces.end(), [](auto& a, auto& b) { return a.second < b.second; })->first;
    std::vector<double> fe; for (auto& z : fotos) if (z.w == w && z.h == h && z.focal > 0) fe.push_back(z.focal);
    r.focal_supuesta = focal <= 0 && fe.empty(); double f0 = focal > 0 ? focal : fe.empty() ? 0.75 * std::max(w, h) : mediana(fe);

    // 2. Base de datos en memoria: una cámara para todas.
    std::shared_ptr<colmap::Database> db = colmap::OpenSqliteDatabase(colmap::kInMemorySqliteDatabasePath);
    colmap::Camera cam = colmap::Camera::CreateFromModelId(colmap::kInvalidCameraId, colmap::CameraModelId::kSimplePinhole, f0, w, h); cam.has_prior_focal_length = !r.focal_supuesta; cam.camera_id = db->WriteCamera(cam);
    colmap::Rig rig; rig.AddRefSensor(cam.SensorId()); rig.SetRigId(db->WriteRig(rig)); std::vector<colmap::image_t> ids; std::map<colmap::image_t, size_t> de;
    {
        colmap::DatabaseTransaction tr(db.get());
        for (size_t i = 0; i < n; i++) {
            Foto& z = fotos[i]; if (z.w != w || z.h != h) continue;
            colmap::Image im; im.SetName(f[i].filename().string()); im.SetCameraId(cam.camera_id); im.SetImageId(db->WriteImage(im));
            colmap::Frame fr; fr.SetRigId(rig.RigId()); fr.AddDataId(im.DataId()); db->WriteFrame(fr);
            db->WriteKeypoints(im.ImageId(), z.k); db->WriteDescriptors(im.ImageId(), z.d); ids.push_back(im.ImageId()); de[im.ImageId()] = i; z = Foto();
        }
    }
    r.s_puntos = segundos(t0); t0 = Reloj::now();

    // 3. Todas las parejas, con su geometría comprobada.
    {
        colmap::FeatureMatchingOptions mo; mo.use_gpu = false; mo.num_threads = hilos; colmap::TwoViewGeometryOptions go;
        auto cache = std::make_shared<colmap::FeatureMatcherCache>(ids.size(), db); colmap::FeatureMatcherController m(mo, go, cache);
        if (!m.Setup()) throw std::runtime_error("no se han podido preparar las parejas");
        std::vector<std::pair<colmap::image_t, colmap::image_t>> t, l; for (size_t i = 0; i < ids.size(); i++) for (size_t j = 0; j < i; j++) t.emplace_back(ids[j], ids[i]);
        for (size_t i = 0; i < t.size(); i += 32) { l.assign(t.begin() + i, t.begin() + std::min(i + 32, t.size())); { colmap::DatabaseTransaction tr(db.get()); m.Match(l); } if (!sigue(0.3f + 0.4f * float(i) / float(t.size()))) throw Cancelado(); }
    }
    r.rasgos = uint32_t(db->NumKeypoints()); r.parejas = uint32_t(db->NumMatches()); r.buenas = uint32_t(db->NumInlierMatches()); r.s_parejas = segundos(t0); t0 = Reloj::now();

    // 4. Colocar.
    auto rs = std::make_shared<colmap::ReconstructionManager>(); float v = 0.7f; auto parado = [&] { return !sigue(v); };
    if (metodo == ESC_COLMAP_GLOBAL) {
        colmap::GlobalPipelineOptions o; o.num_threads = hilos; o.random_seed = 0; colmap::GlobalPipeline p(o, db, rs); p.SetCheckIfStoppedFunc(parado); p.AddCallback(colmap::GlobalPipeline::MODEL_UPDATE_CALLBACK, [&] { v += (0.99f - v) * 0.2f; }); p.Run();
    } else {
        auto o = std::make_shared<colmap::IncrementalPipelineOptions>(); o->num_threads = hilos; o->random_seed = 0; o->extract_colors = false; o->min_model_size = 3; size_t puestas = 0;
        colmap::IncrementalPipeline p(o, db, rs); p.SetCheckIfStoppedFunc(parado); p.AddCallback(colmap::IncrementalPipeline::NEXT_IMAGE_REG_CALLBACK, [&] { v = 0.7f + 0.29f * std::min(1.f, float(++puestas) / float(ids.size())); }); p.Run();
    }
    if (parado()) throw Cancelado();
    std::shared_ptr<colmap::Reconstruction> m; for (size_t i = 0; i < rs->Size(); i++) if (!m || rs->Get(i)->NumRegImages() > m->NumRegImages()) m = rs->Get(i);
    if (!m || m->NumRegImages() < 3 || !m->NumPoints3D()) throw std::runtime_error("las fotos no tienen bastante en común");

    // 5. El mismo marco que el motor propio: centro de lo que se ve en el origen, arriba el de las fotos y cámaras a distancia 1.
    std::vector<double> e[3], ds; for (auto& [_, p] : m->Points3D()) for (int i = 0; i < 3; i++) e[i].push_back(p.xyz[i]);
    Eigen::Vector3d c(mediana(e[0]), mediana(e[1]), mediana(e[2])), up(0, 0, 0); std::map<size_t, colmap::Rigid3d> ps;
    for (auto i : m->RegImageIds()) { auto p = m->Image(i).CamFromWorld(); ps[de.at(i)] = p; ds.push_back((m->Image(i).ProjectionCenter() - c).norm()); up += p.rotation().inverse() * Eigen::Vector3d(0, -1, 0); }
    double s = 1 / std::max(mediana(ds), 1e-12); Eigen::Quaterniond g = Eigen::Quaterniond::FromTwoVectors(up, Eigen::Vector3d::UnitY());
    fs::path sp = d / "sparse/0"; fs::create_directories(sp); std::string t = "# Colocadas con COLMAP, solo con las fotos: el tamaño no es real\n"; char l[600];
    for (auto& [i, p] : ps) { Eigen::Quaterniond q = (p.rotation() * g.inverse()).normalized(); Eigen::Vector3d x = (p.rotation() * c + p.translation()) * s; snprintf(l, sizeof l, "%zu %.17g %.17g %.17g %.17g %.17g %.17g %.17g 1 ", i + 1, q.w(), q.x(), q.y(), q.z(), x.x(), x.y(), x.z()); t += l + f[i].filename().string() + "\n\n"; }
    const colmap::Camera& k = m->Camera(cam.camera_id); snprintf(l, sizeof l, "1 PINHOLE %d %d %.12g %.12g %.12g %.12g\n", w, h, k.FocalLengthX(), k.FocalLengthY(), k.PrincipalPointX(), k.PrincipalPointY()); escribe(sp / "cameras.txt", l);
    std::string q; size_t j = 0; for (auto& [_, p] : m->Points3D()) { Eigen::Vector3d x = g * (p.xyz - c) * s; snprintf(l, sizeof l, "%zu %.9g %.9g %.9g 128 128 128 1\n", ++j, x.x(), x.y(), x.z()); q += l; }
    escribe(sp / "points3D.txt", q); escribe(sp / "images.txt", t);
    r.puestas = uint32_t(ps.size()); r.puntos = uint32_t(j); m->UpdatePoint3DErrors(); r.error = float(m->ComputeMeanReprojectionError()); r.focal = float(k.MeanFocalLength()); r.s_colocar = segundos(t0); return r;
}
}  // namespace

const char* esc_colmap_version(void) { return ESC_COLMAP_VERSION; }

int32_t esc_colmap_coloca(const char* dataset, int32_t metodo, float focal, uint32_t lado, uint32_t hilos, uint8_t (*progreso)(float, void*), void* usuario, EscColmapInforme* informe, char* error, size_t cabe) {
    auto falla = [&](const char* t) { if (error && cabe) { size_t n = std::min(strlen(t), cabe - 1); while (n && (t[n] & 0xC0) == 0x80) n--; memcpy(error, t, n); error[n] = 0; } return -1; };
    if (!dataset) return falla("faltan datos");
    if (!hilos) hilos = std::min(6u, std::max(1u, std::thread::hardware_concurrency()));
    // Los hilos solo apuntan por dónde van; el aviso sale siempre de aquí, el hilo que llama.
    std::atomic<float> paso{0}; std::atomic<bool> para{false}, fin{false}; auto sigue = [&](float p) { float a = paso; while (p > a && !paso.compare_exchange_weak(a, p)) {} return !para; };
    FLAGS_minloglevel = google::GLOG_ERROR;
    int32_t r = -1; std::string t; EscColmapInforme i{};
    std::thread h([&] {
        try { i = trabaja(dataset, metodo, focal, int(lado ? lado : 1600), int(hilos), sigue); r = 0; }
        catch (const Cancelado&) { r = 1; }
        catch (const std::exception& e) { t = e.what(); }
        catch (...) { t = "fallo interno de COLMAP"; }
        fin = true;
    });
    while (!fin) { if (progreso && !para && !progreso(paso, usuario)) para = true; std::this_thread::sleep_for(std::chrono::milliseconds(50)); }
    h.join();
    if (r < 0) return falla(t.empty() ? "fallo interno de COLMAP" : t.c_str());
    if (!r && informe) *informe = i;
    return r;
}
