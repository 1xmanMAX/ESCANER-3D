// Lo que COLMAP pide al enlazar y aquí no va: las redes (ONNX), el índice de faiss y OpenImageIO. Si alguna vez se llamara, da un error claro.
#include "colmap/feature/aliked.h"
#include "colmap/feature/index.h"
#include "colmap/feature/loma.h"
#include "colmap/feature/onnx_matchers.h"
#include "colmap/sensor/bitmap.h"

#include <stdexcept>

namespace colmap {
[[noreturn]] static void falta(const char* q) { throw std::runtime_error(std::string("esta versión de COLMAP va sin ") + q); }

std::unique_ptr<FeatureDescriptorIndex> FeatureDescriptorIndex::Create(Type, int) { falta("faiss"); }

// Bitmap: solo memoria; las fotos las lee el puente.
Bitmap::Bitmap() : width_(0), height_(0), channels_(0), linear_colorspace_(false) {}
Bitmap::Bitmap(int w, int h, bool rgb, bool lineal) : width_(w), height_(h), channels_(rgb ? 3 : 1), linear_colorspace_(lineal), data_(size_t(w) * h * (rgb ? 3 : 1)) {}
Bitmap::Bitmap(const Bitmap& o) : width_(o.width_), height_(o.height_), channels_(o.channels_), linear_colorspace_(o.linear_colorspace_), data_(o.data_) {}
Bitmap::Bitmap(Bitmap&& o) noexcept = default;
Bitmap& Bitmap::operator=(Bitmap&& o) noexcept = default;
Bitmap& Bitmap::operator=(const Bitmap& o) { return *this = Bitmap(o); }
bool Bitmap::Read(const std::filesystem::path&, bool, bool) { return false; }
Bitmap Bitmap::Clone() const { return *this; }
Bitmap Bitmap::CloneAsGrey() const { if (!IsGrey()) falta("conversión a gris"); return *this; }
}  // namespace colmap
