// Copyright 2026 UKM. BSD-3-Clause.
//
// libEposCmdSim.so: a stand-in for the maxon EPOS Command Library with the same C functions
// (the subset the LLE uses). Each (port, node) is a simulated EPOS4 + EC 90 flat axis.
//
// It lets the real code paths (lle_hardware with mock:=false, lle_driver's ctypes driver) run
// without hardware: point library_path / library_path parameter at this file. It is a test
// tool, not a motor model for control design.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace
{

constexpr uint32_t kOk = 0;
constexpr uint32_t kErrNotEnabled = 0x34000001;  // "device not enabled" style code
constexpr uint32_t kErrBadHandle = 0x10000003;
constexpr uint32_t kErrBadMode = 0x0F00FFBC;
constexpr uint32_t kErrBadObject = 0x06020000;

struct Axis
{
  bool enabled = false;
  bool fault = false;
  int8_t mode = 1;  // PPM
  double pos = 0.0;        // increments
  double vel = 0.0;        // rpm
  double cur = 0.0;        // mA
  double target = 0.0;     // increments
  double demand = 0.0;     // increments (trajectory generator output)
  double current_must = 0.0;
  uint32_t profile_vel = 1000, profile_acc = 10000, profile_dec = 10000;
  std::map<uint32_t, int64_t> objects;
  std::chrono::steady_clock::time_point last = std::chrono::steady_clock::now();

  void step(double counts_per_rev)
  {
    const auto now = std::chrono::steady_clock::now();
    double elapsed = std::min(std::chrono::duration<double>(now - last).count(), 2.0);
    last = now;
    // integrate in 1 ms sub-steps, so slow polling still gives the right motion
    while (elapsed > 0.0) {
      const double dt = std::min(elapsed, 0.001);
      elapsed -= dt;
      integrate(dt, counts_per_rev);
    }
  }

  void integrate(double dt, double counts_per_rev)
  {
    if (!enabled || dt <= 0.0) {
      vel = 0.0;
      cur = 0.0;
      return;
    }
    const double prev = pos;
    if (mode == -3) {  // current mode: torque on the rotor (J = 2875 g cm^2, + link)
      const double kt = 0.0712, inertia = 2.875e-4 + 0.02, damping = 0.05;
      double w = vel * 2.0 * M_PI / 60.0;
      w += (current_must * 1e-3 * kt - damping * w) / inertia * dt;
      vel = w * 60.0 / (2.0 * M_PI);
      pos += w * dt * counts_per_rev / (2.0 * M_PI);
      cur = current_must;
      demand = pos;
      return;
    }
    if (mode == 1) {  // PPM: move the demand towards the target at the profile velocity
      const double vmax = profile_vel / 60.0 * counts_per_rev;  // inc/s
      demand += std::clamp(target - demand, -vmax * dt, vmax * dt);
    } else {  // CSP
      demand = target;
    }
    pos += (demand - pos) * std::min(1.0, dt / 0.01);
    vel = (pos - prev) / dt / counts_per_rev * 60.0;
    cur = 2.0 * vel;  // plausible, not physical
  }
};

struct Device
{
  std::string port;
  std::map<uint16_t, Axis> axes;
};

std::mutex g_mutex;
std::map<void *, std::unique_ptr<Device>> g_devices;
const double kCountsPerRev = [] {
    const char * env = std::getenv("EPOS_SIM_COUNTS_PER_REV");
    return env ? std::atof(env) : 2048.0;
  }();

Axis * axis(void * h, uint16_t node, uint32_t * err)
{
  auto it = g_devices.find(h);
  if (it == g_devices.end()) {
    if (err) {*err = kErrBadHandle;}
    return nullptr;
  }
  Axis & a = it->second->axes[node];
  a.step(kCountsPerRev);
  if (err) {*err = kOk;}
  return &a;
}

}  // namespace

extern "C" {

void * VCS_OpenDevice(char * dev, char * stack, char * iface, char * port, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  if (err) {*err = kOk;}
  if (!dev || !stack || !iface || !port) {
    if (err) {*err = kErrBadHandle;}
    return nullptr;
  }
  auto d = std::make_unique<Device>();
  d->port = port;
  void * h = d.get();
  g_devices.emplace(h, std::move(d));
  std::fprintf(stderr, "[EposCmdSim] opened simulated %s on %s %s\n", dev, iface, port);
  return h;
}

int VCS_SetProtocolStackSettings(void * h, uint32_t, uint32_t, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  *err = g_devices.count(h) ? kOk : kErrBadHandle;
  return *err == kOk;
}

int VCS_CloseDevice(void * h, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  *err = g_devices.erase(h) ? kOk : kErrBadHandle;
  return *err == kOk;
}

int VCS_GetErrorInfo(uint32_t code, char * buf, uint16_t size)
{
  if (!buf || size == 0) {return 0;}
  std::snprintf(buf, size, "EposCmdSim error 0x%08X", code);
  return 1;
}

int VCS_SetObject(void * h, uint16_t node, uint16_t index, uint8_t sub, void * data, uint32_t n,
  uint32_t * written, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  int64_t v = 0;
  std::memcpy(&v, data, std::min<uint32_t>(n, sizeof(v)));
  if (n == 4) {v = *static_cast<int32_t *>(data);}
  a->objects[(static_cast<uint32_t>(index) << 8) | sub] = v;
  if (index == 0x6084) {a->profile_dec = static_cast<uint32_t>(v);}
  if (written) {*written = n;}
  return 1;
}

int VCS_GetObject(void * h, uint16_t node, uint16_t index, uint8_t sub, void * data, uint32_t n,
  uint32_t * read, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  int32_t v = 0;
  switch (index) {
    case 0x607A: v = static_cast<int32_t>(std::lround(a->target)); break;   // target position
    case 0x6062: v = static_cast<int32_t>(std::lround(a->demand)); break;   // position demand
    case 0x606B: v = static_cast<int32_t>(std::lround(a->vel)); break;      // velocity demand
    case 0x30D0: v = static_cast<int32_t>(std::lround(a->cur)); break;      // current demand
    default: {
        auto it = a->objects.find((static_cast<uint32_t>(index) << 8) | sub);
        if (it == a->objects.end()) {
          *err = kErrBadObject;
          return 0;
        }
        v = static_cast<int32_t>(it->second);
      }
  }
  std::memcpy(data, &v, std::min<uint32_t>(n, sizeof(v)));
  if (read) {*read = std::min<uint32_t>(n, sizeof(v));}
  return 1;
}

int VCS_SetMotorType(void * h, uint16_t node, uint16_t, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return axis(h, node, err) != nullptr;
}

int VCS_SetEcMotorParameterEx(void * h, uint16_t node, uint32_t, uint32_t, uint16_t, uint8_t,
  uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  return axis(h, node, err) != nullptr;
}

int VCS_SetOperationMode(void * h, uint16_t node, int8_t mode, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  a->mode = mode;
  return 1;
}

#define SIM_STATE_FN(NAME, BODY) \
  int NAME(void * h, uint16_t node, uint32_t * err) \
  { \
    std::lock_guard<std::mutex> lock(g_mutex); \
    Axis * a = axis(h, node, err); \
    if (!a) {return 0;} \
    BODY; \
    return 1; \
  }

SIM_STATE_FN(VCS_SetEnableState, {
    if (a->fault) {*err = kErrNotEnabled; return 0;}
    a->enabled = true;
    a->target = a->demand = a->pos;
  })
SIM_STATE_FN(VCS_SetDisableState, {a->enabled = false; a->current_must = 0.0;})
SIM_STATE_FN(VCS_SetQuickStopState, {a->enabled = false; a->current_must = 0.0;})
SIM_STATE_FN(VCS_ClearFault, {a->fault = false;})
SIM_STATE_FN(VCS_ActivateProfilePositionMode, {a->mode = 1; a->target = a->demand = a->pos;})
SIM_STATE_FN(VCS_ActivatePositionMode, {a->mode = -1; a->target = a->demand = a->pos;})
SIM_STATE_FN(VCS_ActivateCurrentMode, {a->mode = -3; a->current_must = 0.0;})
SIM_STATE_FN(VCS_HaltPositionMovement, {a->target = a->demand;})

int VCS_GetFaultState(void * h, uint16_t node, int * in_fault, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  *in_fault = a->fault ? 1 : 0;
  return 1;
}

int VCS_GetPositionIs(void * h, uint16_t node, int32_t * v, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  *v = static_cast<int32_t>(std::lround(a->pos));
  return 1;
}

int VCS_GetVelocityIs(void * h, uint16_t node, int32_t * v, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  *v = static_cast<int32_t>(std::lround(a->vel));
  return 1;
}

int VCS_GetCurrentIsEx(void * h, uint16_t node, int32_t * v, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  *v = static_cast<int32_t>(std::lround(a->cur));
  return 1;
}

int VCS_SetPositionProfile(void * h, uint16_t node, uint32_t v, uint32_t acc, uint32_t dec,
  uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  a->profile_vel = v;
  a->profile_acc = acc;
  a->profile_dec = dec;
  return 1;
}

int VCS_MoveToPosition(void * h, uint16_t node, long target, int absolute, int, uint32_t * err)  // NOLINT
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  if (!a->enabled) {*err = kErrNotEnabled; return 0;}
  if (a->mode != 1) {*err = kErrBadMode; return 0;}
  a->target = absolute ? static_cast<double>(target) : a->target + static_cast<double>(target);
  return 1;
}

int VCS_SetPositionMust(void * h, uint16_t node, long target, uint32_t * err)  // NOLINT
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  if (!a->enabled) {*err = kErrNotEnabled; return 0;}
  if (a->mode != -1) {*err = kErrBadMode; return 0;}
  a->target = static_cast<double>(target);
  return 1;
}

int VCS_SetCurrentMustEx(void * h, uint16_t node, int32_t ma, uint32_t * err)
{
  std::lock_guard<std::mutex> lock(g_mutex);
  Axis * a = axis(h, node, err);
  if (!a) {return 0;}
  if (!a->enabled) {*err = kErrNotEnabled; return 0;}
  if (a->mode != -3) {*err = kErrBadMode; return 0;}
  a->current_must = ma;
  return 1;
}

}  // extern "C"
