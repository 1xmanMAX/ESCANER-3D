// Lo que COLMAP pide al enlazar y aquí no va: faiss, las redes (ONNX) y OpenImageIO. Lo que no se usa, si alguna vez se llamara, da un error claro.
#include "colmap/feature/aliked.h"
#include "colmap/feature/index.h"
#include "colmap/feature/loma.h"
#include "colmap/feature/onnx_matchers.h"
#include "colmap/sensor/bitmap.h"

#include <stdexcept>

#ifdef __APPLE__
#define ACCELERATE_NEW_LAPACK
#include <Accelerate/Accelerate.h>
#endif

namespace colmap {
[[noreturn]] static void falta(const char* q) { throw std::runtime_error(std::string("esta versión de COLMAP va sin ") + q); }

std::unique_ptr<FeatureExtractor> CreateLomaFeatureExtractor(const FeatureExtractionOptions&) { falta("LoMa"); }
std::unique_ptr<FeatureMatcher> CreateLomaFeatureMatcher(const FeatureMatchingOptions&) { falta("LoMa"); }
bool LomaExtractionOptions::Check() const { return true; }
bool LomaMatchingOptions::Check() const { return true; }

// En lugar de faiss: los dos más parecidos, exactos, con un producto de matrices por trozos. COLMAP con faiss solo mira 8 grupos de 360 y puede saltarse alguno.
class Exacto : public FeatureDescriptorIndex {
  using M = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
  Eigen::Matrix<uint8_t, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> d_;  // SIFT ya es de 8 bits: la cuarta parte de memoria
  Eigen::VectorXf n_;

 public:
  void Build(const FeatureDescriptorsFloat& d) override { d_ = d.data.cast<uint8_t>(); n_ = d.data.rowwise().squaredNorm(); }
  void Search(int k, const FeatureDescriptorsFloat& q, Eigen::RowMajorMatrixXi& ind, Eigen::RowMajorMatrixXf& dist) const override {
    k = std::min<int>(k, int(d_.rows())); const int B = 1024, nq = int(q.data.rows()), nd = int(d_.rows()), c = int(q.data.cols()); if (k <= 0) { ind.resize(0, 0); dist.resize(0, 0); return; }
    ind.setConstant(nq, k, -1); dist.setConstant(nq, k, std::numeric_limits<float>::infinity()); Eigen::VectorXf nn = q.data.rowwise().squaredNorm(); M t, p(B, B);
    for (int j = 0; j < nd; j += B) {
      const int m = std::min(B, nd - j); t = d_.middleRows(j, m).cast<float>();
      for (int i = 0; i < nq; i += B) {
        const int n = std::min(B, nq - i); p.resize(n, m);
#ifdef __APPLE__
        static const bool sin = getenv("ESC_SIN_ACCELERATE");  // para comparar
        if (sin) p.noalias() = q.data.middleRows(i, n) * t.transpose(); else
        cblas_sgemm(CblasRowMajor, CblasNoTrans, CblasTrans, n, m, c, 1.f, q.data.data() + size_t(i) * c, c, t.data(), c, 0.f, p.data(), m);
#else
        p.noalias() = q.data.middleRows(i, n) * t.transpose();
#endif
        for (int a = 0; a < n; a++) {
          auto e = p.row(a); e = (n_.segment(j, m).transpose().array() + nn[i + a] - 2 * e.array()).matrix(); float* di = &dist(i + a, 0); int* id = &ind(i + a, 0);
          if (!(e.minCoeff() < di[k - 1])) continue;  // casi siempre: vectorizado, sin mirar uno a uno
          for (int b = 0; b < m; b++) if (e[b] < di[k - 1]) { int x = k - 1; for (; x > 0 && di[x - 1] > e[b]; x--) { di[x] = di[x - 1]; id[x] = id[x - 1]; } di[x] = e[b]; id[x] = j + b; }
        }
      }
    }
  }
};
std::unique_ptr<FeatureDescriptorIndex> FeatureDescriptorIndex::Create(Type, int) { return std::make_unique<Exacto>(); }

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
