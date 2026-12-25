// SPDX-License-Identifier: BSD-2-Clause-Patent
//
// Generic AArch64 Darwin platform expert for a supplied Apple-format device
// tree. It derives from XNU's real IODTPlatformExpert and relies on the
// platform's own DT root name ("device-tree") for matching. No board name,
// SoC address or vendor identity is compiled into this source.
//
// The DT must contain the nodes XNU's IODT platform path consumes:
//   /chosen with a CHRP NVRAM proxy (nvram-bank-size, nvram-proxy-data)
//   /options, /cpus, /arm-io and /defaults
// The NVRAM proxy is required so the real IODTNVRAM is published before any
// security initialization. This driver does not fabricate NVRAM or suppress
// a missing one; absent inputs make configure() fail.
//
// Wall clock. As on Apple hardware, an RTC driver (an IORTC subclass) publishes
// the "IORTC" resource and the platform expert forwards the calendar to it.
// XNU's BCM2837 configuration does not wait for that resource before it reads
// the calendar, so the first read waits for it here when the device tree has
// an arm-io node named "rtc" (boot argument rtc-wait-ms, default 3000).
// A driver that sets the boolean property "IORTCReadOnly" cannot write its
// counter (the PMIC RTC of Qualcomm phones). The platform then keeps the wall
// clock as counter + offset, and the kernel keeps the offset on the Data
// volume, as Android's time_daemon keeps it under /data/vendor/time:
// armdt_rtc_restore() takes it once the volume is mounted, and every calendar
// set hands a changed offset to native_rtc_offset_store(). A reading of the
// counter can be wrong (seen: its lowest byte alone), and an offset made from
// one puts every later start far ahead. So an offset is taken only while the
// counter has gone on with the uptime since the restore.

#include <IOKit/IOPlatformExpert.h>
#include <IOKit/IODeviceTreeSupport.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <IOKit/rtc/IORTCController.h>
#include <libkern/c++/OSBoolean.h>
#include <libkern/c++/OSData.h>
#include <libkern/c++/OSIterator.h>
#include <mach/mach_time.h>
#include <pexpert/pexpert.h>
#include <sys/errno.h>

// Observation counters describe actual published nubs, not started drivers.
extern "C" {
volatile uint32_t armdt_platform_configured = 0;
volatile uint32_t armdt_platform_child_count = 0;
volatile uint32_t armdt_platform_cpu_count = 0;
volatile uint32_t armdt_platform_bus_count = 0;
volatile uint32_t armdt_platform_defaults_count = 0;
volatile uint32_t armdt_platform_nvram_proxy = 0;
volatile uint32_t armdt_platform_device_count = 0;
// [0] 1 an RTC node is declared, 2 the IORTC driver was found, 3 it is read-only;
// [1] calendar reads; [2] offset restores; [3] offsets handed to the store;
// [4] last store result.
volatile int32_t armdt_platform_rtc_stats[5] = {};
// The kernel's offset store on the Data volume (kern_exec.c with the owner
// Data mount). A static kernel link needs a definition, so this weak one
// stands in when the kernel has no store.
__attribute__ ((weak)) int native_rtc_offset_store (int64_t offset)
{
  return ENOTSUP;
}
}

class ArmDTPlatform : public IODTPlatformExpert {
  OSDeclareDefaultStructors (ArmDTPlatform)
public:
  bool configure (IOService *provider) override;
  const char *deleteList (void) override;
  const char *excludeList (void) override;
  void getUTCTimeOfDay (clock_sec_t *secs, clock_nsec_t *nsecs) override;
  void setUTCTimeOfDay (clock_sec_t secs, clock_nsec_t nsecs) override;
  int haltRestart (unsigned int type) override;
private:
  bool hasNVRAMProxy (IOService *provider);
  bool createDeviceNubs (IOService *provider);
};

OSDefineMetaClassAndStructors (ArmDTPlatform, IODTPlatformExpert)

namespace {
IORTC *gRTC;
bool gRTCExpected;
bool gRTCWaited;
bool gRTCReadOnly;
bool gRTCOffsetRestored;
int64_t gRTCOffset;
// The counter and the uptime at the restore; a counter of 0 is no reading.
uint64_t gRTCFirstCounter;
uint64_t gRTCFirstUptime;
IOLock *gRTCLock;

// Seconds since the start, sleep included, as the counter counts them.
uint64_t uptimeSeconds (void)
{
  uint64_t nanoseconds = 0;
  absolutetime_to_nanoseconds (mach_continuous_time (), &nanoseconds);
  return nanoseconds / NSEC_PER_SEC;
}

// Whether a counter that read first is now where elapsed seconds take it. Two
// whole seconds of rounding, and 0.1 % for the difference of the two clocks.
__attribute__((no_sanitize("integer")))
bool counterWentOn (uint64_t first, uint64_t now, uint64_t elapsed)
{
  uint64_t expected = first + elapsed, slack = 2 + elapsed / 1000;
  return now + slack >= expected && now <= expected + slack;
}

// The published IORTC driver. Only the first call may wait, and only when the
// device tree declares an RTC; later calls return what is published.
IORTC *rtcService (bool wait)
{
  if (gRTC != nullptr) {
    return gRTC;
  }
  OSDictionary *matching = IOService::resourceMatching ("IORTC");
  if (matching == nullptr) {
    return nullptr;
  }
  IOService *resources;
  if (wait && gRTCExpected && !gRTCWaited) {
    uint32_t waitMs = 3000;
    PE_parse_boot_argn ("rtc-wait-ms", &waitMs, sizeof (waitMs));
    gRTCWaited = true;
    resources = IOService::waitForMatchingService (matching, (uint64_t)waitMs * 1000000ull);
  } else {
    resources = IOService::copyMatchingService (matching);
  }
  matching->release ();
  if (resources == nullptr) {
    return nullptr;
  }
  IORTC *found = OSDynamicCast (IORTC, resources->getProperty ("IORTC"));
  resources->release ();
  if (found == nullptr) {
    return nullptr;
  }
  found->retain ();
  gRTCReadOnly = found->getProperty ("IORTCReadOnly") == kOSBooleanTrue;
  if (!OSCompareAndSwapPtr (nullptr, found, (void * volatile *)&gRTC)) {
    found->release ();
  }
  armdt_platform_rtc_stats[0] = gRTCReadOnly ? 3 : 2;
  return gRTC;
}

// Seconds of the RTC counter itself; 0 when there is no RTC or it cannot be read.
clock_sec_t rtcCounter (bool wait, clock_nsec_t *nsecs)
{
  IORTC *rtc = rtcService (wait);
  clock_sec_t secs = 0;
  clock_nsec_t fraction = 0;
  if (rtc != nullptr) {
    rtc->getUTCTimeOfDay (&secs, &fraction);
  }
  if (nsecs != nullptr) {
    *nsecs = secs ? fraction : 0;
  }
  return secs;
}
}

// The statistics counters wrap by design and the offsets are checked explicitly: no sanitizer runtime calls (the
// RELEASE fileset reference kernel of iOS 27 has no sanitizer runtime).
__attribute__((no_sanitize("integer")))
void ArmDTPlatform::getUTCTimeOfDay (clock_sec_t *secs, clock_nsec_t *nsecs)
{
  *secs = 0;
  *nsecs = 0;
  clock_nsec_t fraction = 0;
  clock_sec_t counter = rtcCounter (true, &fraction);
  if (counter == 0) {
    return;
  }
  armdt_platform_rtc_stats[1] = armdt_platform_rtc_stats[1] + 1;
  int64_t wall = (int64_t)counter;
  if (gRTCReadOnly && gRTCLock != nullptr) {
    IOLockLock (gRTCLock);
    // Explicit overflow checks (no sanitizer runtime call: the RELEASE fileset reference kernel has none).
    if (__builtin_add_overflow (wall, gRTCOffset, &wall)) {
      wall = 0;
    }
    IOLockUnlock (gRTCLock);
  }
  if (wall > 0) {
    *secs = (clock_sec_t)wall;
    *nsecs = fraction;
  }
}

// The statistics counters wrap by design and the offsets are checked explicitly: no sanitizer runtime calls (the
// RELEASE fileset reference kernel of iOS 27 has no sanitizer runtime).
__attribute__((no_sanitize("integer")))
void ArmDTPlatform::setUTCTimeOfDay (clock_sec_t secs, clock_nsec_t nsecs)
{
  IORTC *rtc = rtcService (false);
  if (rtc == nullptr || gRTCLock == nullptr) {
    return;
  }
  if (!gRTCReadOnly) {
    rtc->setUTCTimeOfDay (secs, nsecs);
    return;
  }
  clock_sec_t counter = rtcCounter (false, nullptr);
  if (counter == 0) {
    return;
  }
  // One-second resolution, as the counter has. A set within a second of the
  // current offset (the restore below sets the calendar from it) changes
  // nothing and writes nothing.
  int64_t offset;
  if (__builtin_sub_overflow ((int64_t)secs, (int64_t)counter, &offset)) {
    return;
  }
  uint64_t uptime = uptimeSeconds ();
  IOLockLock (gRTCLock);
  uint64_t first = gRTCFirstCounter, elapsed = uptime - gRTCFirstUptime;
  if (first != 0 && !counterWentOn (first, counter, elapsed)) {
    // The calendar has the new time; only the offset stays as it was.
    IOLockUnlock (gRTCLock);
    IOLog ("ArmDTPlatform: the RTC counter read %llu, %llu s later %llu: offset not taken\n",
        (unsigned long long)first, (unsigned long long)elapsed, (unsigned long long)counter);
    return;
  }
  int64_t delta;
  bool changed = __builtin_sub_overflow (offset, gRTCOffset, &delta) || delta > 1 || delta < -1;
  if (changed) {
    gRTCOffset = offset;
  }
  bool store = changed && gRTCOffsetRestored;
  IOLockUnlock (gRTCLock);
  if (store) {
    armdt_platform_rtc_stats[3] = armdt_platform_rtc_stats[3] + 1;
    armdt_platform_rtc_stats[4] = native_rtc_offset_store (offset);
  }
}

// The kernel calls this once the Data volume is mounted: found says whether it
// read a saved offset. Returns 1 with the wall clock in *wall when the calendar
// should be set from the restored offset, 0 when there is nothing to change.
// It may call again with another offset; the last one counts.
// From here on every changed offset is handed to native_rtc_offset_store().
extern "C" int armdt_rtc_restore (int found, int64_t offset, clock_sec_t *wall)
{
  *wall = 0;
  if (gRTCLock == nullptr) {
    return 0;
  }
  clock_sec_t counter = rtcCounter (true, nullptr);
  uint64_t uptime = uptimeSeconds ();
  IOLockLock (gRTCLock);
  gRTCFirstCounter = counter;
  gRTCFirstUptime = uptime;
  bool apply = found && gRTCReadOnly && counter != 0;
  if (apply) {
    gRTCOffset = offset;
  }
  gRTCOffsetRestored = true;
  IOLockUnlock (gRTCLock);
  armdt_platform_rtc_stats[2] = armdt_platform_rtc_stats[2] + 1;
  int64_t restored;
  if (!apply || __builtin_add_overflow ((int64_t)counter, offset, &restored) || restored <= 0) {
    return 0;
  }
  *wall = (clock_sec_t)restored;
  return 1;
}

// Serialized empty name lists: XNU's processTopLevel() treats a null pointer
// as "every entry" (remove every child), not as "nothing". An empty list
// genuinely selects no entry, so the supplied device tree is preserved.
const char *ArmDTPlatform::deleteList (void)
{
  return "()";
}

const char *ArmDTPlatform::excludeList (void)
{
  return "()";
}

bool ArmDTPlatform::hasNVRAMProxy (IOService *provider)
{
  IORegistryEntry *chosen = provider->childFromPath ("chosen", gIODTPlane);
  if (chosen == nullptr) {
    return false;
  }
  OSData *bankSize = OSDynamicCast (OSData, chosen->getProperty ("nvram-bank-size"));
  OSData *proxyData = OSDynamicCast (OSData, chosen->getProperty ("nvram-proxy-data"));
  bool valid = (bankSize != nullptr) && (bankSize->getLength () == sizeof (uint32_t)) &&
               (proxyData != nullptr) && (proxyData->getLength () != 0);
  chosen->release ();
  return valid;
}

bool ArmDTPlatform::createDeviceNubs (IOService *provider)
{
  IORegistryEntry *bus = provider->childFromPath ("arm-io", gIODTPlane);
  if (bus == nullptr) {
    return false;
  }
  // IODTPlatformExpert's IOPlatformDevice nubs resolve resources through
  // their provider's IOPlatformExpert::getNubResources. They must therefore
  // be attached to this platform expert, not to the arm-io IOPlatformDevice
  // (ArmVirtPlatform uses the same parent relationship). The device-tree
  // parent remains arm-io, so reg/ranges resolution still follows the bus.
  // Publish every real arm-io child, not only the first pattern match. The
  // GIC lives here, and the UFS host/PHY nodes must be visible to their native
  // drivers too. processTopLevel() still uses deleteList()/excludeList().
  OSIterator *iterator = bus->getChildIterator (gIODTPlane);
  bus->release ();
  if (iterator == nullptr) {
    return false;
  }
  uint32_t count = 0;
  IORegistryEntry *entry;
  while ((entry = OSDynamicCast (IORegistryEntry, iterator->getNextObject ())) != nullptr) {
    IOService *nub = createNub (entry);
    if (nub == nullptr) {
      continue;
    }
    if (!nub->attach (this)) {
      nub->release ();
      continue;
    }
    nub->registerService ();
    nub->release ();
    count++;
  }
  iterator->release ();
  armdt_platform_device_count = count;
  return true;
}

// An RTC is declared by a device-tree node named "rtc" anywhere below arm-io,
// the generic node name the devicetree specification gives real-time clocks
// (an SPMI PMIC's RTC sits below its arbiter and PMIC nodes).
static bool declaresRTC (IOService *provider)
{
  IORegistryEntry *bus = provider->childFromPath ("arm-io", gIODTPlane);
  if (bus == nullptr) {
    return false;
  }
  IORegistryIterator *iterator = IORegistryIterator::iterateOver (bus, gIODTPlane, kIORegistryIterateRecursively);
  bus->release ();
  if (iterator == nullptr) {
    return false;
  }
  bool found = false;
  IORegistryEntry *entry;
  while (!found && (entry = iterator->getNextObject ()) != nullptr) {
    found = strcmp (entry->getName (gIODTPlane), "rtc") == 0;
  }
  iterator->release ();
  return found;
}

static void platformStageReset (void)
{
  // PSCI SYSTEM_RESET via the same SMC conduit as the entry reset probe.
  register uint64_t x0 __asm__ ("x0") = 0x84000009;
  register uint64_t x1 __asm__ ("x1") = 0;
  register uint64_t x2 __asm__ ("x2") = 0;
  register uint64_t x3 __asm__ ("x3") = 0;
  __asm__ volatile ("smc #0" : "+r" (x0) : "r" (x1), "r" (x2), "r" (x3) : "memory");
  for (;;) { __asm__ volatile ("wfe"); }
}

// PSCI 0.2 SYSTEM_OFF and SYSTEM_RESET over the SMC conduit platformStageReset uses. Neither returns on success; a
// return means the call was refused, and the caller gets the generic answer.
static uint64_t psciSystemCall (uint64_t function)
{
  register uint64_t x0 __asm__ ("x0") = function;
  register uint64_t x1 __asm__ ("x1") = 0;
  register uint64_t x2 __asm__ ("x2") = 0;
  register uint64_t x3 __asm__ ("x3") = 0;
  __asm__ volatile ("smc #0" : "+r" (x0) : "r" (x1), "r" (x2), "r" (x3) : "memory");
  return x0;
}

// Power off and restart. Without them the generic platform expert has nothing to call, the CPU idles after the shutdown
// notifications, and PEHaltRestart's 30 s timer panics ("Halt/Restart Timed Out", asteroids T40d). Panic restarts are left
// to the generic path, so a panic stays on screen.
int ArmDTPlatform::haltRestart (unsigned int type)
{
  if (type == kPEHaltCPU || type == kPEUPSDelayHaltCPU) {
    uint64_t result = psciSystemCall (0x84000008);  // SYSTEM_OFF
    IOLog ("ArmDTPlatform: PSCI SYSTEM_OFF returned %lld\n", (long long) result);
  } else if (type == kPERestartCPU) {
    uint64_t result = psciSystemCall (0x84000009);  // SYSTEM_RESET
    IOLog ("ArmDTPlatform: PSCI SYSTEM_RESET returned %lld\n", (long long) result);
  }
  return IODTPlatformExpert::haltRestart (type);
}

bool ArmDTPlatform::configure (IOService *provider)
{
  IORegistryEntry *cpus = provider->childFromPath ("cpus", gIODTPlane);
  IORegistryEntry *bus = provider->childFromPath ("arm-io", gIODTPlane);
  IORegistryEntry *defaults = provider->childFromPath ("defaults", gIODTPlane);
  IORegistryEntry *options = provider->childFromPath ("options", gIODTPlane);
  bool structure = (cpus != nullptr) && (bus != nullptr) &&
                   (defaults != nullptr) && (options != nullptr);
  if (cpus != nullptr) { cpus->release (); }
  if (bus != nullptr) { bus->release (); }
  if (defaults != nullptr) { defaults->release (); }
  if (options != nullptr) { options->release (); }
  if (!structure) {
    IOLog ("ArmDTPlatform: required /cpus, /arm-io, /defaults or /options node is absent\n");
    return false;
  }
  if (!hasNVRAMProxy (provider)) {
    IOLog ("ArmDTPlatform: /chosen does not supply a usable CHRP NVRAM proxy\n");
    return false;
  }
  unsigned platformStage = 0;
  PE_parse_boot_argn ("platform-stage", &platformStage, sizeof (platformStage));
  if (platformStage == 1) {
    platformStageReset ();
  }

  // The inherited implementation publishes real IODTNVRAM from /chosen,
  // then attaches the CPU and top-level nubs. No identity or resource is
  // invented here; failure is returned instead of replaced with a stub.
  if (!IODTPlatformExpert::configure (provider)) {
    return false;
  }
  if (platformStage == 2) {
    platformStageReset ();
  }

  OSIterator *iterator = getChildIterator (gIOServicePlane);
  if (iterator == nullptr) {
    return false;
  }
  uint32_t count = 0;
  uint32_t cpuCount = 0;
  uint32_t busCount = 0;
  uint32_t defaultsCount = 0;
  IORegistryEntry *child;
  while ((child = OSDynamicCast (IORegistryEntry, iterator->getNextObject ())) != nullptr) {
    count++;
    OSData *type = OSDynamicCast (OSData, child->getProperty ("device_type"));
    if ((type != nullptr) && (type->getLength () == 4) &&
        (memcmp (type->getBytesNoCopy (), "cpu", 4) == 0)) {
      cpuCount++;
    }
    if (strcmp (child->getName (), "arm-io") == 0) {
      busCount++;
    }
    if (strcmp (child->getName (), "defaults") == 0) {
      defaultsCount++;
    }
  }
  iterator->release ();
  armdt_platform_child_count = count;
  armdt_platform_cpu_count = cpuCount;
  armdt_platform_bus_count = busCount;
  armdt_platform_defaults_count = defaultsCount;
  armdt_platform_nvram_proxy = 1;
  armdt_platform_configured = 1;
  gRTCLock = IOLockAlloc ();
  gRTCExpected = declaresRTC (provider);
  armdt_platform_rtc_stats[0] = gRTCExpected ? 1 : 0;
  // Publish the bus child devices (interrupt controller, VirtIO MMIO, ...)
  // as real IOPlatformDevice nubs. No driver is started here.
  if (!createDeviceNubs (provider)) {
    return false;
  }
  if (platformStage == 3) {
    platformStageReset ();
  }
  // Explicit hardware A/B diagnostic: reach the end of the real platform
  // configuration and panic before publishing the service. The payload's
  // panic-screen probe makes this observable without a serial console.
  unsigned platformProbe = 0;
  PE_parse_boot_argn ("platform-panic", &platformProbe, sizeof (platformProbe));
  if (platformProbe != 0 || platformStage == 4) {
    platformStageReset ();
  }
  registerService ();
  if (platformStage == 5) {
    platformStageReset ();
  }
  return true;
}
