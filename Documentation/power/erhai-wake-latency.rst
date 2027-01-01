Erhai B13 suspend/resume review
================================

Baseline: 7.3.6-sm8750-themojoman-personal-dev+b12, 1 January 2027. The
s2idle cycle started at 16:01:08 WIB, with the external SSD disconnected.
The isolated BOOTTIME trace captured 6468 events, with zero overruns or
lost events. All 3167 matched device callbacks returned zero; suspend
success incremented from one to two and failures remained one.

Measured critical path
----------------------

* Platform sleep (machine_suspend): 42.071 s.
* Resume after machine_suspend returns through thaw_processes: 4.542 s.
* dpm_resume_noirq: 3.667 s, of which qcom-pcie 1c00000.pcie: 3.659 s.
* dpm_resume_early: 0.534 s, including ath12k early callback: 0.532 s.
* dpm_resume: 0.326 s, including ath12k restart callback: 0.280 s.
* Adreno system-resume callback: 13 us; DPU complete callback: 1.471 ms;
  USB DWC3 callback: 6.601 ms. These do not include all later runtime
  activity or panel lighting. Power-key IRQ handler ran after noirq, so
  its timestamp must not be mistaken for the physical wake edge.

The physical panel/touch resumed later: the Novatek display-on callback
was logged 1.087 s after PM suspend exit, then firmware update took
170.8 ms and pen input resumed successfully. The userspace wake chime
started 46 ms after PM exit. Wi-Fi associated within 1.65 s after PM
exit, Bluetooth controller remained powered; audio playback through a
paired Bluetooth device was not tested. No external DP monitor/hub was
connected for this test; its behavior remains a separate validation.

Wi-Fi proposal (experimental, default off)
------------------------------------------

The measured critical path is qcom_pcie_resume_noirq ->
 dw_pcie_resume_noirq -> qcom_pcie_host_init -> pci_pwrctrl_power_on_devices
 -> pwrseq_qcom_wcn_wlan_enable. The existing Erhai WCN7880 vendor
sequence pulses WLAN_EN high for 166 ms, low for 3062 ms, then high;
normal resume reruns that sequence. The delays account for at least
3228 ms of the noirq critical path. The earlier short 50 ms reset failed.

Reference: yzddmr6/linux-sm8750 commit
8438ccc19e96b1e986197228004ce494d0b9db5f introduces BOOTTIME accounting
for WLAN_EN minimum-off time. Its generic 100 ms does not establish
safety for the Erhai WCN7880. Reuse the accounting concept rather than
blindly adopting that value. Keep cold boot, calibration/mission paths,
short/aborted sleep, other hardware, unknown GPIO state and non-s2idle
on the original path. Only an explicitly opt-in normal s2idle cycle
with a previous >=166 ms assertion, recorded disable, at least the
configured gap (never <3062 ms), and logical GPIO readback low is
eligible to reuse its elapsed off time. Consume the record once and
serialize GPIO changes, including the exported CNSS helpers. Do not
change regulator voltages, rail ownership, BT enable, PHY, PCIe, DP,
USB, charging, thermal limits, or wake routing. GPIO readback verifies
software-visible state, not physical rail discharge. Validate hardware
before enabling by default. If the experiment fails, restore the
original sequence (reuse_suspend_off=0 on the next cold boot) and keep
B12 bootable; this patch does not implement in-place link-failure
recovery or prove warm resume is safe.

Separate diagnostic fix
-----------------------

Ath12k pdev setup recreates simulate_fw_crash and device_dp_stats while
the soc debugfs directory survives firmware restart. The duplicate
creation warnings occurred after the successful resume. Make the file
creation idempotent under the existing serialized core setup; no
change to firmware start/stop, IRQ, link or thermal code. Preserve modes.

Other findings (no automatic patch)
-----------------------------------

* DPU vblank timeout pair at 15:54:54, outside this suspend; Chrome
  AV1 4K24 hardware decode selected VaapiVideoDecoder, Iris device
  opened, user reports garbled video. Separate A/B with software decode
  in a temporary profile; do not disable GPU acceleration globally or
  alter panel timing based on this alone. The GMU fenced-write warning
  denotes a successful second retry; no recorded GPU hang/reset.
* USB2 eUSB PHY power_on before phy_init warning on attach/detach, and
  one HS-PHY not in L2 warning; no failed suspend callback. Do not change
  shared USB/DP PHY or bypass clocks. Capture targeted PHY call stack
  with dock/DP disconnected first, then validate USB data + DP + charge.
* FastRPC pending calls on freezer interruption returned -ERESTARTSYS;
  successful suspend followed. Do not stop ADSP or CDSP services blindly.
* UFS urgent BKOPS event is a maintenance request, not an I/O failure.
  No UFS I/O or ext4 error observed. External exFAT dirty warning resolved
  by normal unmount/check; read-only fsck clean, 23026 files.
* Waydroid cgroup/OMX warnings are separate userspace/container issues.
  Network firewall multicast blocks are expected policy, do not weaken.
* PPS charging at 40% and 31-32 C, source 3 A, master/slave charge pumps
  engaged, net battery about +18 to +20 W. Unified policy version 3,
  cap 90%, hysteresis 2%, bypass off, thermal inhibit false. Legacy PPS
  stop at 80% remains a separate protocol safety limit; final 90% cap
  not exercised in this run. No charging changes proposed.

Regression gate before promotion
--------------------------------

Build B13 separately, preserve B12 and safe boot fallback. Verify default
reuse_suspend_off=0 behavior first; then explicitly opt in for a controlled
s2idle trial with no mounted external storage. Compare BOOTTIME traces and
short/long sleep, failed/aborted suspend, cold boot, Wi-Fi association and
real traffic, Bluetooth headset playback/reconnect, repeated cycles,
external DP, USB hub/SSD safe mount and unmount, PPS/fixed PD, and
battery protection. Recheck overnight residency/drain against B12 before
considering default enable. Do not claim the expected ~3.2 s saving until
hardware measurement, no lost connectivity and no increased standby drain.
