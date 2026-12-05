// Copyright 2026 UKM. BSD-3-Clause.

#include "lle_hardware/epos_library.hpp"

#include <dlfcn.h>

#include <sstream>

namespace lle_hardware
{

EposLibrary::~EposLibrary()
{
  if (lib_) {
    dlclose(lib_);
  }
}

std::vector<std::string> EposLibrary::candidate_paths(const std::string & path)
{
  std::vector<std::string> out;
  if (!path.empty()) {
    out.push_back(path);
  }
  for (const char * p : {
      "libEposCmd.so",
      "/usr/lib/libEposCmd.so",
      "/opt/EposCmdLib_6.8.1.0/lib/x86_64/libEposCmd.so.6.8.1.0",
      "/opt/EposCmdLib_6.8.1.0/lib/v8/libEposCmd.so.6.8.1.0",
      "/opt/EposCmdLib_6.8.1.0/lib/v7/libEposCmd.so.6.8.1.0"})
  {
    if (path != p) {
      out.emplace_back(p);
    }
  }
  return out;
}

template<typename F>
static bool bind(void * lib, const char * name, F & fn, std::string & missing)
{
  fn = reinterpret_cast<F>(dlsym(lib, name));
  if (!fn) {
    missing += std::string(missing.empty() ? "" : ", ") + name;
    return false;
  }
  return true;
}

bool EposLibrary::load(const std::string & path, std::string & error)
{
  std::ostringstream tried;
  for (const auto & candidate : candidate_paths(path)) {
    // RTLD_GLOBAL: libEposCmd.so resolves libftd2xx.so symbols at run time.
    lib_ = dlopen(candidate.c_str(), RTLD_NOW | RTLD_GLOBAL);
    if (lib_) {
      loaded_path_ = candidate;
      break;
    }
    tried << "\n  " << candidate << ": " << dlerror();
  }
  if (!lib_) {
    error = "could not load the EPOS Command Library. Tried:" + tried.str() +
      "\nInstall it with the maxon EPOS_Linux_Library install.sh, or set library_path.";
    return false;
  }

  std::string missing;
  bind(lib_, "VCS_OpenDevice", OpenDevice, missing);
  bind(lib_, "VCS_SetProtocolStackSettings", SetProtocolStackSettings, missing);
  bind(lib_, "VCS_CloseDevice", CloseDevice, missing);
  bind(lib_, "VCS_GetErrorInfo", GetErrorInfo, missing);
  bind(lib_, "VCS_SetObject", SetObject, missing);
  bind(lib_, "VCS_GetObject", GetObject, missing);
  bind(lib_, "VCS_SetMotorType", SetMotorType, missing);
  bind(lib_, "VCS_SetEcMotorParameterEx", SetEcMotorParameterEx, missing);
  bind(lib_, "VCS_SetOperationMode", SetOperationMode, missing);
  bind(lib_, "VCS_SetEnableState", SetEnableState, missing);
  bind(lib_, "VCS_SetDisableState", SetDisableState, missing);
  bind(lib_, "VCS_SetQuickStopState", SetQuickStopState, missing);
  bind(lib_, "VCS_ClearFault", ClearFault, missing);
  bind(lib_, "VCS_GetFaultState", GetFaultState, missing);
  bind(lib_, "VCS_GetPositionIs", GetPositionIs, missing);
  bind(lib_, "VCS_GetVelocityIs", GetVelocityIs, missing);
  bind(lib_, "VCS_GetCurrentIsEx", GetCurrentIsEx, missing);
  bind(lib_, "VCS_ActivateProfilePositionMode", ActivateProfilePositionMode, missing);
  bind(lib_, "VCS_SetPositionProfile", SetPositionProfile, missing);
  bind(lib_, "VCS_MoveToPosition", MoveToPosition, missing);
  bind(lib_, "VCS_HaltPositionMovement", HaltPositionMovement, missing);
  bind(lib_, "VCS_ActivatePositionMode", ActivatePositionMode, missing);
  bind(lib_, "VCS_SetPositionMust", SetPositionMust, missing);
  bind(lib_, "VCS_ActivateCurrentMode", ActivateCurrentMode, missing);
  bind(lib_, "VCS_SetCurrentMustEx", SetCurrentMustEx, missing);

  if (!missing.empty()) {
    error = loaded_path_ + " is missing symbols: " + missing;
    dlclose(lib_);
    lib_ = nullptr;
    return false;
  }
  return true;
}

std::string EposLibrary::error_info(uint32_t error_code) const
{
  std::ostringstream os;
  os << "0x" << std::hex << error_code;
  if (GetErrorInfo) {
    char buf[256] = {0};
    if (GetErrorInfo(error_code, buf, sizeof(buf))) {
      os << " (" << buf << ")";
    }
  }
  return os.str();
}

}  // namespace lle_hardware
