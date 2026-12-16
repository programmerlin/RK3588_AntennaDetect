#include "../include/ResMLP.h"

#include <algorithm>
#include <cstdio>
#include <limits>
#include <new>

namespace resmlp {

// ============================================================
//  构造 / 析构 / 内存管理
// ============================================================

ResMLP::ResMLP() : loaded_(false) {
    for (int i = 0; i < NUM_BLOCKS; i++) {
        blocks_[i] = BlockWeights();
    }
}

ResMLP::~ResMLP() { freeAll(); }

float* ResMLP::allocF(int n) {
    if (n <= 0) return nullptr;
    float* p = new (std::nothrow) float[n]();
    if (!p) std::cerr << "[ResMLP] allocF(" << n << ") failed" << std::endl;
    return p;
}

void ResMLP::freeAll() {
    loaded_ = false;
    calibratedVoltage_ = false;
    planeHeightMeters_ = Z_FIXED;
    for (int i = 0; i < NUM_BLOCKS; i++) {
        auto& b = blocks_[i];
        delete[] b.w1;      b.w1 = nullptr;
        delete[] b.b1;      b.b1 = nullptr;
        delete[] b.bn1_g;   b.bn1_g = nullptr;
        delete[] b.bn1_b;   b.bn1_b = nullptr;
        delete[] b.bn1_m;   b.bn1_m = nullptr;
        delete[] b.bn1_v;   b.bn1_v = nullptr;
        delete[] b.w2;      b.w2 = nullptr;
        delete[] b.b2;      b.b2 = nullptr;
        delete[] b.bn2_g;   b.bn2_g = nullptr;
        delete[] b.bn2_b;   b.bn2_b = nullptr;
        delete[] b.bn2_m;   b.bn2_m = nullptr;
        delete[] b.bn2_v;   b.bn2_v = nullptr;
        delete[] b.sw;      b.sw = nullptr;
        delete[] b.sb;      b.sb = nullptr;
    }
    delete[] final_w_;   final_w_ = nullptr;
    delete[] final_b_;   final_b_ = nullptr;
    delete[] buf_in_;    buf_in_ = nullptr;
    delete[] buf_out_;   buf_out_ = nullptr;
    delete[] buf_skip_;  buf_skip_ = nullptr;
    delete[] buf_final_; buf_final_ = nullptr;
}

// ============================================================
//  内部运算
// ============================================================

void ResMLP::linear(const float* x, int inDim,
                    const float* w, const float* b, int outDim,
                    float* y) {
    // w: (outDim, inDim) row-major
    for (int i = 0; i < outDim; i++) {
        float sum = b ? b[i] : 0.0f;
        for (int j = 0; j < inDim; j++) {
            sum += x[j] * w[i * inDim + j];
        }
        y[i] = sum;
    }
}

void ResMLP::batchnorm(const float* x, int n,
                       const float* g, const float* beta,
                       const float* m, const float* v,
                       float eps, float* y) {
    for (int i = 0; i < n; i++) {
        y[i] = g[i] * (x[i] - m[i]) / std::sqrt(v[i] + eps) + beta[i];
    }
}

void ResMLP::relu(float* x, int n) {
    for (int i = 0; i < n; i++)
        if (x[i] < 0.0f) x[i] = 0.0f;
}

void ResMLP::mish(float* x, int n) {
    // mish(x) = x * tanh(ln(1 + e^x))
    for (int i = 0; i < n; i++) {
        float e = std::exp(x[i]);
        float softplus = std::log(1.0f + e);
        x[i] *= std::tanh(softplus);
    }
}

void ResMLP::add(const float* a, const float* b, int n, float* y) {
    for (int i = 0; i < n; i++) y[i] = a[i] + b[i];
}

// ============================================================
//  BasicBlock 前向
// ============================================================

void ResMLP::forwardBlock(const BlockWeights& blk,
                          const float* input, float* output) {
    int d = blk.out_dim;

    // 关键约束: input 可能与 output/buf_out_ 指向同一区域.
    // 方案:
    //   L1 → buf_in_   BN1 → buf_skip_   Mish → buf_skip_
    //   L2 → buf_in_   BN2 → buf_in_
    //   组合 + Mish → output

    linear(input, blk.in_dim, blk.w1, blk.b1, d, buf_in_);
    batchnorm(buf_in_, d, blk.bn1_g, blk.bn1_b, blk.bn1_m, blk.bn1_v, 1e-5f, buf_skip_);
    mish(buf_skip_, d);

    linear(buf_skip_, d, blk.w2, blk.b2, d, buf_in_);
    batchnorm(buf_in_, d, blk.bn2_g, blk.bn2_b, blk.bn2_m, blk.bn2_v, 1e-5f, buf_in_);

    // buf_in_ 此时为 block(x) (BN2 之后, 未经过最终 Mish)

    if (blk.has_shortcut) {
        // 有残差: output = Mish(block(x) + shortcut(x))
        linear(input, blk.in_dim, blk.sw, blk.sb, d, buf_skip_);
        add(buf_in_, buf_skip_, d, output);
        mish(output, d);
    } else {
        // 无残差: output = Mish(block(x))
        mish(buf_in_, d);
        std::memcpy(output, buf_in_, d * sizeof(float));
    }
}

// ============================================================
//  坐标与特征变换
// ============================================================

template <typename Real>
static void extractFeatures(Real x, Real y, Real z, Real* feat) {
    for (int channel = 0; channel < 4; ++channel) {
        const Real dx = x - static_cast<Real>(CENTERS[channel][0]);
        const Real dy = y - static_cast<Real>(CENTERS[channel][1]);
        const Real dz = z - static_cast<Real>(CENTERS[channel][2]);
        const Real elevation = std::atan2(dz, std::sqrt(dx*dx + dy*dy));
        const Real azimuth = std::atan2(dy, dx);
        feat[channel*2] = std::sin(elevation);
        feat[channel*2+1] = std::sin(azimuth);
        feat[8+channel*2] = std::cos(elevation);
        feat[8+channel*2+1] = std::cos(azimuth);
        feat[16+channel] = std::sqrt(dx*dx + dy*dy + dz*dz);
    }
}

// ============================================================
//  相位 → 电压 转换
// ============================================================

std::vector<float> ResMLP::phasesToVoltages(
    const std::vector<float>& phasesDeg,
    const float coeffs[4][3]) {
    std::vector<float> v(4, 0.0f);
    for (int i = 0; i < 4 && i < (int)phasesDeg.size(); i++) {
        float ph = phasesDeg[i];
        if (ph < 100.0f) ph += 360.0f;
        float a = coeffs[i][0], b = coeffs[i][1], c = coeffs[i][2];
        float D = b*b - 4.0f*a*(c - ph);
        float volt = 0.0f;
        if (D < 0.0f) {
            if (std::abs(b) > 1e-6f) volt = (ph - c) / b;
        } else {
            float sD = std::sqrt(D);
            float V1 = (-b + sD) / (2.0f*a);
            float V2 = (-b - sD) / (2.0f*a);
            bool ok1 = (V1 >= 0.0f && V1 <= 14.0f);
            bool ok2 = (V2 >= 0.0f && V2 <= 14.0f);
            if (ok1 && ok2) volt = (std::abs(V1-7.0f) <= std::abs(V2-7.0f)) ? V1 : V2;
            else if (ok1) volt = V1;
            else if (ok2) volt = V2;
            else if (std::abs(b) > 1e-6f) volt = (ph - c) / b;
        }
        if (volt < 0.0f) volt = 0.0f;
        if (volt > 14.0f) volt = 14.0f;
        v[i] = volt;
    }
    return v;
}

std::vector<float> ResMLP::calibratedVoltages(const std::vector<float>& phases) const {
    std::vector<float> result(4);
    const double mid = (double(voltageMin_) + voltageMax_) / 2;
    for (int channel = 0; channel < 4; ++channel) {
        const double a = voltageCoeffs_[channel][0];
        const double b = voltageCoeffs_[channel][1];
        const double c = voltageCoeffs_[channel][2];
        const double low = (a*voltageMin_ + b)*voltageMin_ + c;
        const double span = (voltageMax_ - voltageMin_) * (a*(voltageMax_+voltageMin_) + b);
        const double slope = 2*a*voltageMin_ + b;
        const double firstDelta = std::fmod(phases[channel] - std::fmod(low,360) + 720, 360);
        double best = std::numeric_limits<double>::infinity();
        // Where two equivalent phases are achievable, use the voltage closer to mid-range.
        for (double delta = firstDelta; delta <= span; delta += 360) {
            const double voltage = voltageMin_ + 2*delta / (slope + std::sqrt(slope*slope + 4*a*delta));
            if (voltage >= voltageMin_ - 1e-6 && voltage <= voltageMax_ + 1e-6 &&
                std::abs(voltage-mid) < best) {
                best = std::abs(voltage-mid);
                result[channel] = std::max(voltageMin_, std::min(voltageMax_, float(voltage)));
            }
        }
        if (!std::isfinite(best)) return {};
    }
    return result;
}

// ============================================================
//  权重加载
// ============================================================

bool ResMLP::load(const std::string& weightPath) try {
    freeAll();
    static_assert(sizeof(float) == 4 && std::numeric_limits<float>::is_iec559,
                  "ResMLP requires IEEE 754 float32 weights");

    std::ifstream f(weightPath, std::ios::binary);
    if (!f.is_open()) {
        std::cerr << "[ResMLP] 无法打开: " << weightPath << std::endl;
        return false;
    }

    uint32_t magic = 0;
    if (!f.read(reinterpret_cast<char*>(&magic), sizeof(magic)) || magic != 0x504D4C52) {
        std::cerr << "[ResMLP] 无效的 magic: 0x" << std::hex << magic << std::endl;
        return false;
    }

    uint32_t numT = 0;
    constexpr uint32_t expectedTensors = NUM_BLOCKS * 12 + 4 + 2;
    if (!f.read(reinterpret_cast<char*>(&numT), sizeof(numT)) ||
        (numT != expectedTensors && numT != expectedTensors + 4)) {
        std::cerr << "[ResMLP] Invalid tensor count" << std::endl;
        return false;
    }

    // 读取所有 tensor 到 map
    std::map<std::string, std::vector<float>> tensors;
    for (uint32_t i = 0; i < numT; i++) {
        uint32_t nlen = 0;
        if (!f.read(reinterpret_cast<char*>(&nlen), sizeof(nlen)) || !nlen || nlen > 256)
            return false;
        std::string name(nlen, '\0');
        if (!f.read(&name[0], nlen))
            return false;
        uint32_t dlen = 0;
        if (!f.read(reinterpret_cast<char*>(&dlen), sizeof(dlen)) || !dlen ||
            dlen > static_cast<uint32_t>(MAX_HIDDEN * MAX_HIDDEN))
            return false;
        std::vector<float> data(dlen);
        if (!f.read(reinterpret_cast<char*>(data.data()), dlen * sizeof(float)) ||
            !std::all_of(data.begin(), data.end(), [](float v) { return std::isfinite(v); }) ||
            !tensors.emplace(name, std::move(data)).second)
            return false;
    }
    if (f.peek() != std::char_traits<char>::eof() || f.bad())
        return false;
    f.close();

    // 辅助: 获取 tensor
    auto T = [&](const std::string& n) -> const std::vector<float>* {
        auto it = tensors.find(n);
        return (it != tensors.end()) ? &it->second : nullptr;
    };

    // 验证并获取 tensor 大小
    auto check = [&](const std::string& n, int expected) -> const std::vector<float>* {
        auto* p = T(n);
        if (!p || (int)p->size() != expected) {
            std::cerr << "[ResMLP] " << n << " 缺失/大小不匹配"
                      << " (期望 " << expected << ", 实际 "
                      << (p ? (int)p->size() : -1) << ")" << std::endl;
            return nullptr;
        }
        return p;
    };

    auto copyTensor = [&](const std::string& name, int count, float*& dest) {
        auto* tensor = check(name, count);
        if (!tensor || !(dest = allocF(count)))
            return false;
        std::memcpy(dest, tensor->data(), count * sizeof(float));
        return true;
    };

    const bool calibrated = numT == expectedTensors + 4;
    const int width = calibrated ? 128 : 64;
    const int dimensions[] = {20, width, 2*width, 4*width, 2*width, width, width/2};
    if (calibrated) {
        const auto* means = check("input.mean", 20);
        const auto* scales = check("input.scale", 20);
        const auto* coefficients = check("voltage.coefficients", 12);
        // Stored as [plane height in mm, minimum V, maximum V].
        const auto* settings = check("voltage.settings", 3);
        if (!means || !scales || !coefficients || !settings ||
            (*settings)[0] <= 0 || (*settings)[1] < 0 || (*settings)[2] > 14 ||
            (*settings)[1] >= (*settings)[2] ||
            !std::all_of(scales->begin(), scales->end(), [](float value) { return value > 0; }))
            return false;
        planeHeightMeters_ = (*settings)[0]/1000.0;
        voltageMin_ = (*settings)[1];
        voltageMax_ = (*settings)[2];
        std::copy(means->begin(), means->end(), featureMean_);
        std::copy(scales->begin(), scales->end(), featureScale_);
        for (int i = 0; i < 4; ++i) {
            const double a = (*coefficients)[3*i];
            const double b = (*coefficients)[3*i+1];
            const double span = (voltageMax_ - voltageMin_) * (a*(voltageMax_+voltageMin_) + b);
            if (2*a*voltageMin_ + b <= 0 || 2*a*voltageMax_ + b <= 0 ||
                span < 360 || span >= 720)
                return false;
            std::copy_n(coefficients->begin() + 3*i, 3, voltageCoeffs_[i]);
        }
    }

    for (int bi = 0; bi < 6; bi++) {
        const int inD = dimensions[bi];
        const int outD = dimensions[bi+1];
        auto& blk = blocks_[bi];
        blk.in_dim = inD;
        blk.out_dim = outD;

        char prefix[32];
        std::snprintf(prefix, sizeof(prefix), "layers.%d", bi);

        auto fmt = [&](const char* suffix) -> std::string {
            return std::string(prefix) + suffix;
        };

        if (!copyTensor(fmt(".block.0.weight"), outD * inD, blk.w1) ||
            !copyTensor(fmt(".block.0.bias"), outD, blk.b1) ||
            !copyTensor(fmt(".block.1.weight"), outD, blk.bn1_g) ||
            !copyTensor(fmt(".block.1.bias"), outD, blk.bn1_b) ||
            !copyTensor(fmt(".block.1.running_mean"), outD, blk.bn1_m) ||
            !copyTensor(fmt(".block.1.running_var"), outD, blk.bn1_v) ||
            !copyTensor(fmt(".block.3.weight"), outD * outD, blk.w2) ||
            !copyTensor(fmt(".block.3.bias"), outD, blk.b2) ||
            !copyTensor(fmt(".block.4.weight"), outD, blk.bn2_g) ||
            !copyTensor(fmt(".block.4.bias"), outD, blk.bn2_b) ||
            !copyTensor(fmt(".block.4.running_mean"), outD, blk.bn2_m) ||
            !copyTensor(fmt(".block.4.running_var"), outD, blk.bn2_v)) {
            freeAll();
            return false;
        }

        blk.has_shortcut = (bi == 2 || bi == 3);
        if (blk.has_shortcut &&
            (!copyTensor(fmt(".shortcut.weight"), outD * inD, blk.sw) ||
             !copyTensor(fmt(".shortcut.bias"), outD, blk.sb))) {
            freeAll();
            return false;
        }
    }

    if (!copyTensor("layers.7.weight", 8 * dimensions[NUM_BLOCKS], final_w_) ||
        !copyTensor("layers.7.bias", 8, final_b_)) {
        freeAll();
        return false;
    }

    // 分配工作缓冲区 (最大 256)
    buf_in_   = allocF(MAX_HIDDEN);
    buf_out_  = allocF(MAX_HIDDEN);
    buf_skip_ = allocF(MAX_HIDDEN);
    buf_final_ = allocF(8);
    if (!buf_in_ || !buf_out_ || !buf_skip_ || !buf_final_) {
        freeAll();
        return false;
    }

    calibratedVoltage_ = calibrated;
    loaded_ = true;
    std::cout << "[ResMLP] Loaded width " << width << ", plane Z = "
              << planeHeightMeters_ << " m" << std::endl;
    return true;
} catch (const std::bad_alloc&) {
    freeAll();
    return false;
}

// ============================================================
//  前向推理
// ============================================================

std::vector<float> ResMLP::predictFromXYZ(double x, double y, double z) {
    auto phases = predictPhasesFromXYZ(x, y, z);
    if (phases.empty()) return {};
    return calibratedVoltage_ ? calibratedVoltages(phases) : phasesToVoltages(phases);
}

std::vector<float> ResMLP::predictPhasesFromXYZ(double x, double y, double z) {
    if (!loaded_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) ||
        (calibratedVoltage_ && std::abs(z - planeHeightMeters_) > 1e-6))
        return {};

    if (calibratedVoltage_) {
        double features[20];
        extractFeatures(x, y, z, features);
        for (int i = 0; i < 20; ++i)
            buf_out_[i] = (features[i] - featureMean_[i]) / featureScale_[i];
    } else {
        extractFeatures(float(x), float(y), float(z), buf_out_);
    }
    for (const auto& block : blocks_) forwardBlock(block, buf_out_, buf_out_);
    linear(buf_out_, blocks_[NUM_BLOCKS-1].out_dim, final_w_, final_b_, 8, buf_final_);

    std::vector<float> phases(4);
    for (int i = 0; i < 4; ++i) {
        const double sine = buf_final_[i], cosine = buf_final_[i+4];
        if (!std::isfinite(sine) || !std::isfinite(cosine) || (sine == 0 && cosine == 0))
            return {};
        const double degree = std::atan2(sine, cosine) * 180 / M_PI;
        phases[i] = degree < 0 ? degree + 360 : degree;
    }
    return phases;
}

std::vector<float> ResMLP::predict(float thetaDeg, float phiDeg, float zFixed) {
    float thetaRad = thetaDeg * (float)M_PI / 180.0f;
    float phiRad   = phiDeg * (float)M_PI / 180.0f;
    float tanTh = std::tan(thetaRad);
    if (std::abs(tanTh) < 1e-6f) tanTh = (tanTh >= 0.0f) ? 1e-6f : -1e-6f;
    float rho = zFixed / tanTh;
    float x = rho * std::cos(phiRad);
    float y = rho * std::sin(phiRad);
    return predictFromXYZ(x, y, zFixed);
}

} // namespace resmlp
