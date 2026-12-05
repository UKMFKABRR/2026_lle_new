// Copyright 2026 UKM. BSD-3-Clause.
//
// Thin run-time binding to the maxon EPOS Command Library (libEposCmd.so).
//
// The library is loaded with dlopen() instead of being linked, so the workspace builds on
// machines without the maxon library (CI, laptops, the mock mode) and the library path can be
// set from the ros2_control parameters. Only the functions the LLE needs are bound; their
// signatures follow Definitions.h of EPOS Command Library 6.8.1.0 for Linux.

#ifndef LLE_HARDWARE__EPOS_LIBRARY_HPP_
#define LLE_HARDWARE__EPOS_LIBRARY_HPP_

#include <cstdint>
#include <string>
#include <vector>

namespace lle_hardware
{

// Operation modes (Definitions.h). On EPOS4 the library maps Position Mode to Cyclic
// Synchronous Position (CSP) and Current Mode to Cyclic Synchronous Torque (CST).
constexpr int8_t OMD_PROFILE_POSITION_MODE = 1;
constexpr int8_t OMD_POSITION_MODE = -1;
constexpr int8_t OMD_CURRENT_MODE = -3;

constexpr uint16_t MT_EC_SINUS_COMMUTATED_MOTOR = 10;

class EposLibrary
{
public:
  using Handle = void *;

  EposLibrary() = default;
  ~EposLibrary();
  EposLibrary(const EposLibrary &) = delete;
  EposLibrary & operator=(const EposLibrary &) = delete;

  // Tries `path` first, then the usual install locations. Returns false and fills `error`
  // if no candidate could be opened or a required symbol is missing.
  bool load(const std::string & path, std::string & error);
  bool loaded() const {return lib_ != nullptr;}
  const std::string & loaded_path() const {return loaded_path_;}

  static std::vector<std::string> candidate_paths(const std::string & path);

  // Human readable text for an EPOS error code.
  std::string error_info(uint32_t error_code) const;

  // --- bound functions (all return non-zero on success, as the C API) ---
  Handle (*OpenDevice)(char *, char *, char *, char *, uint32_t *) = nullptr;
  int (*SetProtocolStackSettings)(Handle, uint32_t, uint32_t, uint32_t *) = nullptr;
  int (*CloseDevice)(Handle, uint32_t *) = nullptr;
  int (*GetErrorInfo)(uint32_t, char *, uint16_t) = nullptr;

  int (*SetObject)(Handle, uint16_t, uint16_t, uint8_t, void *, uint32_t, uint32_t *,
    uint32_t *) = nullptr;
  int (*GetObject)(Handle, uint16_t, uint16_t, uint8_t, void *, uint32_t, uint32_t *,
    uint32_t *) = nullptr;
  int (*SetMotorType)(Handle, uint16_t, uint16_t, uint32_t *) = nullptr;
  int (*SetEcMotorParameterEx)(Handle, uint16_t, uint32_t, uint32_t, uint16_t, uint8_t,
    uint32_t *) = nullptr;

  int (*SetOperationMode)(Handle, uint16_t, int8_t, uint32_t *) = nullptr;
  int (*SetEnableState)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*SetDisableState)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*SetQuickStopState)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*ClearFault)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*GetFaultState)(Handle, uint16_t, int *, uint32_t *) = nullptr;

  int (*GetPositionIs)(Handle, uint16_t, int32_t *, uint32_t *) = nullptr;
  int (*GetVelocityIs)(Handle, uint16_t, int32_t *, uint32_t *) = nullptr;
  int (*GetCurrentIsEx)(Handle, uint16_t, int32_t *, uint32_t *) = nullptr;

  int (*ActivateProfilePositionMode)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*SetPositionProfile)(Handle, uint16_t, uint32_t, uint32_t, uint32_t, uint32_t *) = nullptr;
  int (*MoveToPosition)(Handle, uint16_t, long, int, int, uint32_t *) = nullptr;  // NOLINT
  int (*HaltPositionMovement)(Handle, uint16_t, uint32_t *) = nullptr;

  int (*ActivatePositionMode)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*SetPositionMust)(Handle, uint16_t, long, uint32_t *) = nullptr;  // NOLINT

  int (*ActivateCurrentMode)(Handle, uint16_t, uint32_t *) = nullptr;
  int (*SetCurrentMustEx)(Handle, uint16_t, int32_t, uint32_t *) = nullptr;

private:
  void * lib_ = nullptr;
  std::string loaded_path_;
};

}  // namespace lle_hardware

#endif  // LLE_HARDWARE__EPOS_LIBRARY_HPP_
