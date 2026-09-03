#pragma once
#include <Eigen/Core>

#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <cstdint>

namespace convex_core {

inline float NaNf() { return std::numeric_limits<float>::quiet_NaN(); }
inline bool isFinite(float v) { return std::isfinite(v); }

struct GridSpec {
  float res;      // voxel_resolution
  float half_x;   // x_max_ (= map_size_x_)
  float half_y;   // y_max_ (= map_size_y_)
};

struct Params {
  float alpha_vertical;
  float alpha_horizontal;
  float d;              // eugrid_dist_ (hypot(dx,dz) <= d)
  // z_min_rel / z_max_rel は残してもよいが、このhppでは使わない
  float z_min_rel;
  float z_max_rel;
  int   median_window = 3;
  int   median_iters  = 50;
};

struct Grid2D {
  GridSpec gs;
  int rows;   // x bins
  int cols;   // y bins
  Eigen::MatrixXf m; // rows x cols

  static Grid2D make(const GridSpec& gs_) {
    Grid2D g;
    g.gs = gs_;

    const float minx = -gs_.half_x;
    const float maxx =  gs_.half_x;
    const float miny = -gs_.half_y;
    const float maxy =  gs_.half_y;

    // grid_map::GridMap::setGeometry(length, res) と同じセル数：cells=floor(length/res)
    g.rows = std::max(1, (int)std::lround((maxx - minx) / gs_.res));
    g.cols = std::max(1, (int)std::lround((maxy - miny) / gs_.res));
    if (g.rows < 1) g.rows = 1;
    if (g.cols < 1) g.cols = 1;

    g.m = Eigen::MatrixXf::Constant(g.rows, g.cols, NaNf());
    return g;
  }
};

inline bool worldToIndex(const Grid2D& g, float x, float y, int& ix, int& iy) {
  const float minx = -g.gs.half_x;
  const float miny = -g.gs.half_y;

  const float fx = (x - minx) / g.gs.res;
  const float fy = (y - miny) / g.gs.res;

  int ix_raw = static_cast<int>(std::floor(fx + 1e-6f));
  int iy_raw = static_cast<int>(std::floor(fy + 1e-6f));
  ix = (g.rows - 1) - ix_raw;
  iy = (g.cols - 1) - iy_raw;

  return (0 <= ix && ix < g.rows && 0 <= iy && iy < g.cols);
}

inline void indexToWorld(const Grid2D& g, int ix, int iy, float& x, float& y) {
  const float minx = -g.gs.half_x;
  const float miny = -g.gs.half_y;
  const int ix_raw = (g.rows - 1) - ix;
  const int iy_raw = (g.cols - 1) - iy;

  x = minx + float(ix_raw) * g.gs.res;
  y = miny + float(iy_raw) * g.gs.res;
}

inline Eigen::Matrix2f Rz(float yaw_rad) {
  const float c = std::cos(yaw_rad);
  const float s = std::sin(yaw_rad);
  Eigen::Matrix2f R;
  R << c, -s,
       s,  c;
  return R;
}

inline Eigen::Matrix<float,3,Eigen::Dynamic>
rotateYawCloud(const Eigen::Matrix<float,3,Eigen::Dynamic>& cloud, float yaw_rad) {
  if(yaw_rad == 0.0f) return cloud;
  Eigen::Matrix2f R = Rz(yaw_rad);
  Eigen::Matrix<float,3,Eigen::Dynamic> out(3, cloud.cols());
  out.row(2) = cloud.row(2);
  out.topRows<2>() = R * cloud.topRows<2>();
  return out;
}

// --------------------
// median fill (NaN only)
// --------------------
inline bool medianFillOnce(Eigen::MatrixXf& m, int w) {
  const int half = w / 2;
  const int R = (int)m.rows();
  const int C = (int)m.cols();
  Eigen::MatrixXf out = m;
  bool changed = false;

  std::vector<float> buf;
  buf.reserve((size_t)w * (size_t)w);

  for (int i=0;i<R;i++){
    for (int j=0;j<C;j++){
      if (isFinite(m(i,j))) continue;

      buf.clear();
      for (int di=-half; di<=half; di++){
        for (int dj=-half; dj<=half; dj++){
          const int ni=i+di, nj=j+dj;
          if (ni<0||ni>=R||nj<0||nj>=C) continue;
          const float v = m(ni,nj);
          if (isFinite(v)) buf.push_back(v);
        }
      }

      if (!buf.empty()){
        auto mid = buf.begin() + (buf.size()/2);
        std::nth_element(buf.begin(), mid, buf.end());
        out(i,j) = *mid;
        changed = true;
      }
    }
  }

  m.swap(out);
  return changed;
}

inline bool medianFilterOnce(Eigen::MatrixXf& m, int w)
{
  const int half = w / 2;
  const int R = (int)m.rows();
  const int C = (int)m.cols();
  Eigen::MatrixXf out = m;
  bool changed = false;

  std::vector<float> buf;
  buf.reserve((size_t)w * (size_t)w);

  for (int i=0;i<R;i++){
    for (int j=0;j<C;j++){

      buf.clear();
      for (int di=-half; di<=half; di++){
        for (int dj=-half; dj<=half; dj++){
          const int ni=i+di, nj=j+dj;
          if (ni<0||ni>=R||nj<0||nj>=C) continue;
          const float v = m(ni,nj);
          if (isFinite(v)) buf.push_back(v);
        }
      }

      // 近傍に有限値が無いなら何もしない
      if (buf.empty()) continue;

      auto mid = buf.begin() + (buf.size()/2);
      std::nth_element(buf.begin(), mid, buf.end());
      const float med = *mid;

      const float cur = m(i,j);

      // NaN は埋める，有限値も更新（差があるときだけ changed）
      if (!isFinite(cur) || med != cur) {
        out(i,j) = med;
        changed = true;
      }
    }
  }

  m.swap(out);
  return changed;
}

inline void addMedian(Eigen::MatrixXf& dst, const Eigen::MatrixXf& src, int w, int iters) {
  dst = src;
  for (int it=0; it<iters; it++){
    if (!medianFilterOnce(dst, w)) break;
  }
}

// --------------------
// envelope core (convexHullAndInterpolate equivalent; no PCL)
// pts: (u,z) on a stripe. u = x or y
// --------------------
using UZ = std::pair<float,float>;
inline std::vector<float> makeSamplesN(float min_u, int n, float res) {
  if (n < 1) n = 1;
  std::vector<float> xs;
  xs.reserve((size_t)n);
  for (int k=0; k<n; ++k) xs.push_back(min_u + float(k)*res);
  return xs;
}

inline void densifyUZ(std::vector<UZ>& pts, float res) {
  if (pts.size() < 2) return;
  std::sort(pts.begin(), pts.end(), [](const UZ& a, const UZ& b){ return a.first < b.first; });

  std::vector<UZ> out;
  out.reserve(pts.size()*2);

  float pu = NaNf(), pz = NaNf();
  for (auto& p : pts){
    const float u = p.first;
    const float z = p.second;
    if (!isFinite(u) || !isFinite(z)) continue;

    if (isFinite(pu)){
      const float du = u-pu;
      const float dz = z-pz;
      const float dist = std::hypot(du,dz);
      if (dist > res){
        const int n = (int)std::ceil(dist/res);
        for (int s=1; s<n; s++){
          const float r = float(s)/float(n);
          out.emplace_back(pu + r*du, pz + r*dz);
        }
      }
    }

    out.emplace_back(u,z);
    pu=u; pz=z;
  }

  pts.swap(out);
}

struct Seg { int i,j; float key; };

inline void envelopeUZ(const std::vector<UZ>& pts_in,
                       float alpha, float d, float res,
                       float min_u, float max_u,
                       const std::vector<float>& samples,
                       std::vector<float>& out_z)
{
  out_z.assign(samples.size(), NaNf());
  if (pts_in.size() < 2) return;

  std::vector<UZ> pts = pts_in;
  densifyUZ(pts, res);
  if (pts.size() < 2) return;

  std::sort(pts.begin(), pts.end(), [](const UZ& a, const UZ& b){ return a.first < b.first; });

  const int N = (int)pts.size();
  std::vector<Seg> segs;
  segs.reserve((size_t)N*4);

  for (int i=0;i<N;i++){
    const float ui = pts[i].first;
    const float zi = pts[i].second;
    for (int j=i+1;j<N;j++){
      const float uj = pts[j].first;
      const float zj = pts[j].second;

      const float du = uj-ui;
      if (du > d) break;
      if (du > alpha) continue;

      const float dz = zj-zi;
      if (std::hypot(du,dz) > d) continue;

      segs.push_back({i,j,std::max(zi,zj)});
    }
  }

  std::sort(segs.begin(), segs.end(), [](const Seg& a, const Seg& b){ return a.key > b.key; });

  std::vector<float> best(samples.size(), -std::numeric_limits<float>::infinity());
  std::vector<uint8_t> filled(samples.size(), 0);

  const float s0 = samples.front();

  for (auto& s : segs){
    const float ui = pts[s.i].first, zi = pts[s.i].second;
    const float uj = pts[s.j].first, zj = pts[s.j].second;
    const float denom = (uj-ui);
    if (std::fabs(denom) < 1e-12f) continue;

    const float umin = std::max(min_u, std::min(ui,uj));
    const float umax = std::min(max_u, std::max(ui,uj));
    if (umax < min_u || umin > max_u) continue;

    int k0 = (int)std::ceil((umin - s0)/res);
    int k1 = (int)std::floor((umax - s0)/res);
    k0 = std::max(k0, 0);
    k1 = std::min(k1, (int)samples.size()-1);
    if (k0>k1) continue;

    for (int k=k0;k<=k1;k++){
      const float u = samples[k];
      const float t = (u-ui)/denom;
      const float z = zi + t*(zj-zi);

      if (!filled[k] || z > best[k]){
        best[k] = z;
        filled[k] = 1;
      }
    }
  }

  // 前後埋め
  float last=0.0f; bool has=false;
  for (size_t k=0;k<samples.size();k++){
    if (filled[k]){ last=best[k]; has=true; }
    else if (has){ best[k]=last; filled[k]=1; }
  }
  float next=0.0f; has=false;
  for (int k=(int)samples.size()-1;k>=0;k--){
    if (filled[k]){ next=best[k]; has=true; }
    else if (has){ best[k]=next; filled[k]=1; }
  }

  for (size_t k=0;k<samples.size();k++){
    out_z[k] = filled[k] ? best[k] : NaNf();
  }
}

// --------------------
// processOneYaw (Eigen core)
// input_cloud_world: (x,y,z) in world/frame
// yaw_deg: degree
// return: world grid (elevation) as Grid2D
// --------------------
inline void lockClipGridFromCenter(Grid2D& g, float z_min_rel, float z_max_rel)
{
  const int R = g.rows;
  const int C = g.cols;

  int cx = 0, cy = 0;
  if (!worldToIndex(g, 0.0f, 0.0f, cx, cy)) {
    cx = (R - 1) / 2;
    cy = (C - 1) / 2;
  }

  const float z0 = g.m(cx, cy);
  if (!isFinite(z0)) return;

  const float thr_hi = z0 + z_max_rel;
  const float thr_lo = z0 + z_min_rel;
  const float lock_max = z0 + z_max_rel * 1.5f;  // ← 固定値
  const float lock_min = z0 +z_min_rel * 1.0f;  // ← 固定値

  auto scan_x = [&](int iy, int start, int end, int step)
  {
    bool locked = false;
    float lock_z = NaNf();

    for (int ix = start; ix != end; ix += step) {
      float& z = g.m(ix, iy);

      if (locked) { z = lock_z; continue; }
      if (!isFinite(z)) continue;

      if (z > thr_hi) {
        locked = true;
        lock_z = lock_max;
        z = lock_z;
      }
      else if (z < thr_lo) {
        locked = true;
        lock_z = lock_min;
        z = lock_z;
      }
    }
  };

  auto scan_y = [&](int ix, int start, int end, int step)
  {
    bool locked = false;
    float lock_z = NaNf();

    for (int iy = start; iy != end; iy += step) {
      float& z = g.m(ix, iy);

      if (locked) { z = lock_z; continue; }
      if (!isFinite(z)) continue;

      if (z > thr_hi) {
        locked = true;
        lock_z = lock_max;
        z = lock_z;
      }
      else if (z < thr_lo) {
        locked = true;
        lock_z = lock_min;
        z = lock_z;
      }
    }
  };

  for (int iy = 0; iy < C; ++iy) {
    scan_x(iy, cx, R, +1);
    scan_x(iy, cx, -1, -1);
  }

  for (int ix = 0; ix < R; ++ix) {
    scan_y(ix, cy, C, +1);
    scan_y(ix, cy, -1, -1);
  }
}


// --------------------
// processOneYaw (Eigen core)
// input_cloud_world: (x,y,z) in world/frame
// yaw_deg: degree
// return: world grid (elevation) as Grid2D
// --------------------
inline Grid2D processOneYaw_Eigen(
    const Eigen::Matrix<float,3,Eigen::Dynamic>& input_cloud_world,
    int yaw_deg,
    const GridSpec& gs,
    const Params& ap)
{
  const float yaw = float(yaw_deg) * float(M_PI/180.0f);

  if (input_cloud_world.cols() == 0) {
    return Grid2D::make(gs);
  }
  // (A) world -> yaw frame
  const auto cloud_yaw = rotateYawCloud(input_cloud_world, +yaw);

  // (B0) yaw frame で一旦グリッド化（max z）
  Grid2D raw = Grid2D::make(gs);
  for (int k=0; k<cloud_yaw.cols(); k++){
    const float x = cloud_yaw(0,k);
    const float y = cloud_yaw(1,k);
    const float z = cloud_yaw(2,k);
    if (!isFinite(x)||!isFinite(y)||!isFinite(z)) continue;
    int ix,iy;
    if (!worldToIndex(raw, x, y, ix, iy)) continue;
    float& v = raw.m(ix,iy);
    if (!isFinite(v) || z > v) v = z;
  }

  Grid2D raw_med = raw;
  // addMedian(raw_med.m, raw.m, ap.median_window, ap.median_iters);

  // Eigen::Matrix<float,3,Eigen::Dynamic> cloud_yaw_clipped = cloud_yaw;
  // Grid2D raw2 = Grid2D::make(gs);
  // for (int k=0; k<cloud_yaw_clipped.cols(); k++){
  //   const float x = cloud_yaw_clipped(0,k);
  //   const float y = cloud_yaw_clipped(1,k);
  //   const float z = cloud_yaw_clipped(2,k);
  //   if (!isFinite(x)||!isFinite(y)||!isFinite(z)) continue;
  //   int ix,iy;
  //   if (!worldToIndex(raw2, x, y, ix, iy)) continue;
  //   float& v = raw2.m(ix,iy);
  //   if (!isFinite(v) || z > v) v = z;
  // }

  // // 以降は raw2 を使う
  // raw = raw2;
  lockClipGridFromCenter(raw_med, ap.z_min_rel, ap.z_max_rel);
  // (C) median


  // (D) vertical envelope: per column(iy), u=x
  Grid2D vertical = Grid2D::make(gs);
  const float minx = -gs.half_x;
  const float maxx_c = minx + float(raw_med.rows - 1) * gs.res;
  const auto xs = makeSamplesN(minx, raw_med.rows, gs.res);

  for (int iy=0; iy<raw_med.cols; iy++){
    std::vector<UZ> uz;
    uz.reserve((size_t)raw_med.rows);

    for (int ix=0; ix<raw_med.rows; ix++){
      const float z = raw_med.m(ix,iy);
      if (!isFinite(z)) continue;
      float x,y;
      indexToWorld(raw_med, ix, iy, x, y);
      uz.emplace_back(x, z);
    }

    std::vector<float> envz;
    envelopeUZ(uz, ap.alpha_vertical, ap.d, gs.res, minx, maxx_c, xs, envz);

    float y_line;
    { float tx,ty; indexToWorld(raw_med, 0, iy, tx, ty); y_line = ty; }

    for (size_t k=0; k<xs.size(); k++){
      const float z = envz[k];
      if (!isFinite(z)) continue;
      int ix2, iy2;
      if (!worldToIndex(vertical, xs[k], y_line, ix2, iy2)) continue;
      float& v = vertical.m(ix2, iy2);
      if (!isFinite(v) || z > v) v = z;
    }
  }

  // (E) horizontal envelope: per row(ix), u=y
  Grid2D horizontal = Grid2D::make(gs);
  const float miny = -gs.half_y;
  const float maxy_c = miny + float(vertical.cols - 1) * gs.res;
  const auto ys = makeSamplesN(miny, vertical.cols, gs.res);

  for (int ix=0; ix<vertical.rows; ix++){
    std::vector<UZ> uz;
    uz.reserve((size_t)vertical.cols);

    for (int iy=0; iy<vertical.cols; iy++){
      const float z = vertical.m(ix,iy);
      if (!isFinite(z)) continue;
      float x,y;
      indexToWorld(vertical, ix, iy, x, y);
      uz.emplace_back(y, z);
    }

    std::vector<float> envz;
    envelopeUZ(uz, ap.alpha_horizontal, ap.d, gs.res, miny, maxy_c, ys, envz);

    float x_line;
    { float tx,ty; indexToWorld(vertical, ix, 0, tx, ty); x_line = tx; }

    for (size_t k=0; k<ys.size(); k++){
      const float z = envz[k];
      if (!isFinite(z)) continue;
      int ix2, iy2;
      if (!worldToIndex(horizontal, x_line, ys[k], ix2, iy2)) continue;
      float& v = horizontal.m(ix2, iy2);
      if (!isFinite(v) || z > v) v = z;
    }
  }

  // (F) elevation in yaw frame: median fill
  Grid2D elev_yaw = horizontal;
  addMedian(elev_yaw.m, horizontal.m, ap.median_window, ap.median_iters);

  // (G) yaw grid -> world grid
  Grid2D elev_world = Grid2D::make(gs);
  const Eigen::Matrix2f R_w2y = Rz(+yaw);

  for (int ix=0; ix<elev_world.rows; ix++){
    for (int iy=0; iy<elev_world.cols; iy++){
      float xw,yw;
      indexToWorld(elev_world, ix, iy, xw, yw);

      const Eigen::Vector2f pw(xw,yw);
      const Eigen::Vector2f py = R_w2y * pw;

      int ax,ay;
      if (!worldToIndex(elev_yaw, py.x(), py.y(), ax, ay)) continue;
      const float z = elev_yaw.m(ax,ay);
      if (!isFinite(z)) continue;

      elev_world.m(ix,iy) = z;
    }
  }

  return elev_world;
}


struct ClipGridSpec {
  double res;     // セル解像度
  double half_x;  // |x| <= half_x
  double half_y;  // |y| <= half_y
};

inline bool isFiniteD(double v) { return std::isfinite(v); }

inline int gridRows(const ClipGridSpec& gs) {
  int r = (int)std::floor((2.0 * gs.half_x) / gs.res);
  return std::max(1, r);
}
inline int gridCols(const ClipGridSpec& gs) {
  int c = (int)std::floor((2.0 * gs.half_y) / gs.res);
  return std::max(1, c);
}

inline bool xyToIndex(const ClipGridSpec& gs, double x, double y, int& ix, int& iy) {
  const double minx = -gs.half_x;
  const double miny = -gs.half_y;
  const int R = gridRows(gs);
  const int C = gridCols(gs);

  const double fx = (x - minx) / gs.res;
  const double fy = (y - miny) / gs.res;

  ix = (int)std::floor(fx);
  iy = (int)std::floor(fy);

  // 上端(+half)ちょうどを最後のセルに入れる
  if (ix == R && std::abs(x - gs.half_x) <= 1e-12) ix = R - 1;
  if (iy == C && std::abs(y - gs.half_y) <= 1e-12) iy = C - 1;

  return (0 <= ix && ix < R && 0 <= iy && iy < C);
}

inline bool xyToIndexClamped(const ClipGridSpec& gs, double x, double y, int& ix, int& iy)
{
  const int R = gridRows(gs);
  const int C = gridCols(gs);
  const double minx = -0.5 * R * gs.res;
  const double miny = -0.5 * C * gs.res;
  const double maxx =  minx + R * gs.res;
  const double maxy =  miny + C * gs.res;

  const double tol = 1e-6 * gs.res;
  if (x < minx - tol || x > maxx + tol || y < miny - tol || y > maxy + tol) return false;

  const double eps = 1e-12;
  const double xc = std::min(std::max(x, minx), maxx - eps);
  const double yc = std::min(std::max(y, miny), maxy - eps);

  const double fx = (xc - minx) / gs.res;
  const double fy = (yc - miny) / gs.res;

  ix = (int)std::floor(fx);
  iy = (int)std::floor(fy);

  ix = std::min(std::max(ix, 0), R - 1);
  iy = std::min(std::max(iy, 0), C - 1);
  return true;
}

inline double clipValue(double prev, double cur, double thresh) {
  const double diff = cur - prev;
  const double s = (diff >= 0.0) ? 1.0 : -1.0;
  return prev + s * thresh;
}

// 1列（iy固定）を x=0 から +X / -X に走査してクリップ
// inline void clipColumnX(Eigen::MatrixXd& Z, int cx, int iy, double z_min, double z_max)
// {
//   const int R = (int)Z.rows();
//   const double NaN = std::numeric_limits<double>::quiet_NaN();

//   // 中心セル高さ（基準）
//   const double z0 = Z(cx, iy);

//   // 中心が NaN なら何もしない（基準が無い）
//   if (!isFiniteD(z0)) return;

//   const double thr_hi = z0 + z_max;
//   const double thr_lo = z0 + z_min;

//   // +X
//   {
//     bool locked = false;
//     double lock_z = NaN;

//     for (int ix = cx; ix < R; ++ix) {
//       double& z = Z(ix, iy);

//       if (locked) {
//         z = lock_z;  // ★ 以降固定（NaNでも埋める）
//         continue;
//       }

//       if (!isFiniteD(z)) continue;

//       if (z > thr_hi) {
//         locked = true;
//         lock_z = thr_hi;
//         z = lock_z;
//       } else if (z < thr_lo) {
//         locked = true;
//         lock_z = thr_lo;
//         z = lock_z;
//       }
//     }
//   }

//   // -X
//   {
//     bool locked = false;
//     double lock_z = NaN;

//     for (int ix = cx; ix >= 0; --ix) {
//       double& z = Z(ix, iy);

//       if (locked) {
//         z = lock_z;
//         continue;
//       }

//       if (!isFiniteD(z)) continue;

//       if (z > thr_hi) {
//         locked = true;
//         lock_z = thr_hi;
//         z = lock_z;
//       } else if (z < thr_lo) {
//         locked = true;
//         lock_z = thr_lo;
//         z = lock_z;
//       }
//     }
//   }
// }

// inline void clipRowY(Eigen::MatrixXd& Z, int ix, int cy, double z_min, double z_max)
// {
//   const int C = (int)Z.cols();
//   const double NaN = std::numeric_limits<double>::quiet_NaN();

//   const double z0 = Z(ix, cy);
//   if (!isFiniteD(z0)) return;

//   const double thr_hi = z0 + z_max;
//   const double thr_lo = z0 + z_min;

//   // +Y
//   {
//     bool locked = false;
//     double lock_z = NaN;

//     for (int iy = cy; iy < C; ++iy) {
//       double& z = Z(ix, iy);

//       if (locked) {
//         z = lock_z;
//         continue;
//       }

//       if (!isFiniteD(z)) continue;

//       if (z > thr_hi) {
//         locked = true;
//         lock_z = thr_hi;
//         z = lock_z;
//       } else if (z < thr_lo) {
//         locked = true;
//         lock_z = thr_lo;
//         z = lock_z;
//       }
//     }
//   }

//   // -Y
//   {
//     bool locked = false;
//     double lock_z = NaN;

//     for (int iy = cy; iy >= 0; --iy) {
//       double& z = Z(ix, iy);

//       if (locked) {
//         z = lock_z;
//         continue;
//       }

//       if (!isFiniteD(z)) continue;

//       if (z > thr_hi) {
//         locked = true;
//         lock_z = thr_hi;
//         z = lock_z;
//       } else if (z < thr_lo) {
//         locked = true;
//         lock_z = thr_lo;
//         z = lock_z;
//       }
//     }
//   }
// }

// points(local_x, local_y, z) をセルに落として max z を作り、
// その後「全縦列でX方向クリップ」→「全横列でY方向クリップ」を実行し、
// points の z をセル値で更新して返す（NaN セルは元 z のまま）
// inline std::vector<Eigen::Vector3d> clipPointsXYColumnsRows(
//     const std::vector<Eigen::Vector3d>& points,
//     const ClipGridSpec& gs,
//     double z_step_thresh = 0.5)
// {
//   const int R = gridRows(gs);
//   const int C = gridCols(gs);
//   // std::cout << "clipPointsXYColumnsRows: grid size = " << R << " x " << C << std::endl;
//   const double NaN = std::numeric_limits<double>::quiet_NaN();

//   Eigen::MatrixXd Z = Eigen::MatrixXd::Constant(R, C, NaN);

//   // build grid: max z
//   for (const auto& p : points) {
//     const double x = p.x();
//     const double y = p.y();
//     const double z = p.z();
//     if (!isFiniteD(x) || !isFiniteD(y) || !isFiniteD(z)) continue;

//     int ix, iy;
//     if (!xyToIndexClamped(gs, x, y, ix, iy)) continue;

//     double& v = Z(ix, iy);
//     if (!isFiniteD(v) || z > v) v = z;
//   }

//   // center indices corresponding to (x=0,y=0) for symmetric ranges
//   int cx = 0, cy = 0;
//   if (!xyToIndexClamped(gs, 0.0, 0.0, cx, cy)) {
//     cx = (R - 1) / 2;
//     cy = (C - 1) / 2;
//   }
//   for (int iy = 0; iy < C; ++iy) {
//     clipColumnX(Z, cx, iy, -z_step_thresh, +z_step_thresh);
//   }

//   // (2) 全横列：y を 0→+Y, 0→-Y
//   for (int ix = 0; ix < R; ++ix) {
//     clipRowY(Z, ix, cy, -z_step_thresh, +z_step_thresh);
//   }

//   // write back to points
//   std::vector<Eigen::Vector3d> out = points;
//   for (auto& p : out) {
//     const double x = p.x();
//     const double y = p.y();
//     if (!isFiniteD(x) || !isFiniteD(y)) continue;

//     int ix, iy;
//     if (!xyToIndexClamped(gs, x, y, ix, iy)) continue;

//     const double zc = Z(ix, iy);
//     if (isFiniteD(zc)) p.z() = zc;
//   }

//   return out;
// }



} // namespace convex_core
