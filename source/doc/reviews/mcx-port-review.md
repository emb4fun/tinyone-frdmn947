# Cortex-M Port Review - MCX-N947

**Round:** 17.12.2026, white-box port review (full tree diff plus live verification)
**Target:** NXP FRDM-MCXN947, 192.168.1.200, firmware v1.42 / web pages v1.22, 150 MHz
**Context:**  the owner completed the port of the v1.41/v1.42 fix wave from the AM335x tree (tinyone-wbt, BeagleBone Black). This review verifies the port: carry-over completeness, platform deltas, and live behavior on the new target.
**Registry impact:** five new findings S-135...S-139 (authority: `security-review-findings.md`, audit item 36). Both trees carry identical copies of registry and consolidated report from this round on.

## 1. Method

1. Tree comparison of both source/ trees (4557 vs 5997 files): set difference plus hash comparison with two-stage normalization - first CR-stripped (142 of 240 size differences were pure EOL noise), then trailing-whitespace-stripped. 98 files remained with real content differences; 19 of them functional, every one reviewed in the diff.
2. Project/build comparison: the SEGGER emProject file list plus the compiled artifact set (Flash Debug .o inventory) defines the actual review surface. This is what caught the two in-scope corrections of section 6 - the source list alone would have missed them.
3. Web page comparison: webpage/romfs/htdocs vs webpage/htdocs, normalized - 13 real differences, all deliberate MCX UI adaptation (section 2).
4. Live verification on the flashed target: the archived probe suite of the December fix phase, plus single-step bisect requests with per-request stack-statistic reads (stat_stack.cgi as the measurement channel).

## 2. Tree diff result - the fix wave carried over

The core security-fix carriers are   byte-identical   between the trees: ipweb.c, web_user.c, web_login.c, web_sid.c, web_login_dummy.c, web_sid_dummy.c, web_ssl.c, uhttpd.c, the real mod_cgi_func.c (uhttp/src/modules), mod_redir.c, web_cgi.c, web_json.c, web_ssi.c, rfctime.c, streamio.c, ip_dhcp.c, ip_dhcpserver.c, talmem.c, tcts.c, ipstack.c (modulo one dead `#if 0` IPv6 block of the upstream), the fsapi layer, mbedtls_psa_support.c - plus the security-relevant configs cfg/http.h, lwipopts.h, the mbedtls confs and tcts_conf.h. That is the complete v1.41/v1.42 fix wave, carried verbatim.

The functional differences, all reviewed and deliberate: platform code (ethernetif.c - the NXP ENET driver, fsl SDK, tal_frdmn947 board/CPU tree, PHY 88E1111), the MCX page set (nav "Update" points to upfw.htm instead of upweb.htm because the MCX has no XFILE web upload; the firmware button reads "Activate" for the SD-temp flow; one charset regression on upboot.htm - cosmetic), nvm.c (f_mkdir of /temp for the temp-upload mode), terminal.c (VCOM removed), xbin.c (xbin_CheckTempUpload for SD0:/temp/upload.bin), fs.c (the deliberately diverged update architecture - no SDRAM for in-memory staging, SD-temp upload, a single firmware update with the web pages intrinsic; the S-135 fix and the S-136 Option-A hard-lock live here), ipweb.h (includes web_wa.h - the WebAuthn module,   not compiled   on either bench), project.h/ipweb_conf.h (platform sizing), tal_conf.h (TAL_ENABLE_RNG), main.c (bootloader offset dummy section, board API).

Cosmetic residue worth one hygiene pass: the upstream MCX tree carries trailing-whitespace noise (142 files), and both trees contain a confusing artifact - a 2680-line copy of the NXP ENET driver named `uhttp/addon/src/mod_cgi_func.c` (not compiled; recommend deletion in both trees). One byte-level note for the record: cert.c differs between the trees in its licence-header formatting only - with comments and blank lines stripped the code is identical (196 lines, checked 19.12.2026), so it is not a functional divergence.

## 3. Platform deltas (reviewed, deliberate)

| Area | MCX | AM335x |
|---|---|---|
| HTTP/TLS client slots | 4 / 4 (TLS-conditional) | 32 / 32 |
| Memory pools (FS/lwIP/Web/TLS) | 6 / 52 / 32 / 184 KB | 64 / 256 / 256 / 2048 KB |
| TLS client task stack | 6144 B (was 4608, S-137) | 6144 B |
| RX task stack | 3072 B (was 2048, S-137) | 2048 B (no data_tmp on the stack) |
| HTTP client task stack | 1536 B (cleartext port serves redirects only) | 6144 B |
| Web root | ROMFS compiled-in (primary.txt marker), XFILE stubbed | XFILE from SD, ROMFS fallback |
| Upload mode | SD-temp (IP_WEB_UPLOAD_MODE_SD_TEMP=1) | in-memory buffer |
| Crypto backend | PSA via ELS hardware (mcuxClEls) + TRNG | PSA software |
| RNG | TAL_ENABLE_RNG, xrand via tal_CPURngHardwarePoll | xrand via tal_CPURngHardwarePoll |
| PBKDF2 login cost | ~3.7 s at 150 MHz (S-134 classes converge at 32 ms) | ~0.9 s |
| iperf | compiled, not started (PROJECT_SUPPORT_IPERF=0 - identical) | identical |

## 4. Findings (S-135...S-139, details in the registry)

    S-135 (fixed and MCX-verified, low)   - the S-094 name-termination pattern applied at all four copy sites (six memcpy statements) of the deliberately diverged MCX fs.c; verified with the crafted-image probe (a 20-byte non-NUL DataName renders as exactly 19 characters - the 20th byte and the adjacent statics are cut).
    S-136 (fixed and MCX-verified, low)   - the MCX has no separate web-image update by design (the pages ride in the firmware); the web-image entry points are hard-locked with explicit errors (owner decision Option A, 12.12.2026) - this also closes the boot degradation via a leftover web1.bin (the mount-failure branch used to serve the fallback romfs). Verified: type=web upload and upgrade are rejected within ~1.6 s with the error redirect, no web1.bin is created.
    S-137 (fixed and MCX-verified, high)   - stack undersizing; the bring-up crash, section 5.
    S-138 (fixed and MCX-verified, low; code applied to both trees)   - the no-redir action-CGI family (an S-103 sweep gap): eight CGIs answered argument-less requests with nothing and the connection idled to the keep-alive timeout; nine explicit 400 branches now.
* **S-139 (fixed, code-verified; the normal Ethernet traffic is the regression channel; low)** - ethernetif data_tmp: the 1518-byte buffer is file-static now and the copy is clamped to sizeof - the cleaner variant (owner decision).
    S-140 (fixed and MCX-verified, medium)   - the S-118 class on the MCX: the SDMMC host transfer waits are software-infinite (~0U = osaWaitForever_c -> OS_WAIT_INFINITE), bounded only by the USDHC hardware timeout interrupts; fixed with the one-line 5000 ms bound in the vendored SDK host file (:20). Verified on the rebuilt image: the boot reads and the upfw slot-name read (a real card read through the bounded chain) carried unchanged - no false expiry.
    S-141 (accepted as a documented limitation, owner decision 12.12.2026; shared code)   - the per-IP single-session model displaces: any cookie-less request from the same source IP regenerates the session sid and silently logs that IP session out. Kick-not-share is the defensive choice inside the per-IP model (handing out an authenticated sid would share the session); the decoupling stays a design package for NAT multi-user. Live-observed twice - the wave5 probe displaced its own session.
    S-142 (fixed and MCX-verified; shared code)   - the 8-entry session table: 8 source IPs with live sessions used to block all new session creation for up to the 10-minute idle timeout. FindSIDEntry evicts now (the oldest anonymous entry first, then the oldest last-access) - new visitors always get a session; the fix is in both trees. Verified on the rebuilt image: ten authenticated requests over one session without false eviction, logout/re-login round-trip clean; the exhaustion trigger itself stays code-verified (the optional 8-alias probe documented).

## 5. The bring-up crash (S-137) - timeline and mechanism

| Time | Observation | Interpretation |
|---|---|---|
| First probe contact (s065, old build) | target dead, output lost | the crash of the bring-up phase |
| Owner stat after the crash | WebClientTls 4608/4608,   0 free   | stack overflow, silent neighbor-slot corruption |
| Bisect 1b (old build) | login err:0, 3.74 s | the login path itself survived: peak 3712/4608 (owner stat) |
| Bisect 2 (old build) | stat_stack.cgi answered 200 | the stat render (~5450 deep) had already silently overflowed into the adjacent slot - the response still completed |
| Bisect 5 (old build) | target dead at the first deeper request (cert.cgi window 4608..5450) | the overflow hit live data |
| Fix + rebuild (6144/3072) | full request set crash-free, peaks 5448/6144 and 1952/3072 | class closed |

Mechanism: the S-052 stack check compares SP only at schedule points - the overflow happens mid-call, so nothing asserts; the destroyed INITIALIZE_STACK fill pattern in the task stat was the evidence. The sizing lesson for the report: the v1.42 hardening (PBKDF2 login, S-134 equalizer) deepened the request path ~700+ bytes beyond the upstream 4608 assumption; the AM335x never showed the class because its 6 KB had the headroom. Pre-fix, the any-session-tier stat render was a crash trigger ~896 bytes of margin away from the anonymous login path.

## 6. in-scope-files.txt corrections (the owner list cross-check)

  `tcts_arm.c`   removed   - not compiled on the MCX: the ARMv8-M-Mainline context-switch port is inline in tcts.c (profile guards at tcts.c:271-285), and the S-052 OS_GetCurrentSP check is active on the M33 (tcts.c:3375).
  `fs_xfile.c` ->   `fs_xfile_dummy.c`   - the compiled variant (XFILE stubbed, ROMFS primary via the primary.txt marker at boot).
  mod_vfs.c is compiled but inert (HTTP_SUPPORT_VFS is commented out in cfg/http.h - same on the AM335x); web_wa.c (WebAuthn) and web_u2f.c exist in the MCX tree but are not referenced by the project.

## 7. Live verification log (192.168.1.200, 12.12.2026, after the S-137/S-138 rebuild)

| Check | Result |
|---|---|
| S-138 family re-test (8 CGIs, argument-less GET, admin) | 8x   HTTP 400 in ~1.56 s   (was: 000 at 7.55-7.57 s, deterministic 2x) |
| wave 5 probe |   6/6   (S-097 bare "HTTP/" -> 307; S-124 digit flood -> 200; S-120 login err:0; S-099 deny-by-default -> 403.htm; S-103 change_pass no-redir -> 400; S-125 sys_ip_mac renders 54:27:8D:BB:EC:6D) |
| s113 HSTS/session cookie | verified (HSTS only on TLS, port-80 redirect without HSTS, Secure cookie flags) |
| s121 logout | verified (sid=0 clearing cookie, server-side invalidation) |
| s077 body cap | verified (413 on both ports, boundary pass at the cap) |
| s090 filename clamp | verified (130-char filename -> clean 400, device stable) |
| s134 login timing | verified (existing 3899 ms vs unknown 3868 ms -   32 ms difference  , converged; login baseline ~3.9 s at 150 MHz) |
| s078 pool gate (4 slots) | verified (block holds, wake-up chain works; serve-after-release 3.56 s - the archived 3 s threshold is AM335x-calibrated, the 150 MHz TLS handshake dominates) |
| S-135 crafted-image probe (fw slot 2, the owner-approved S-094 pattern, after the rebuild) | verified - the 20-byte non-NUL DataName renders as exactly 19 characters (S094CLAMPPROBE + 5 A), the 20th byte and adjacent statics cut |
| S-136 web-image locks (type=web upload + upgrade, after the rebuild) | verified - both rejected within ~1.6 s, 303 -> uperr.htm, error code 1, no web1.bin created |
| S-138 Upload branch (incidental: the S-094 probe multipart carries no redir_ok) | verified - the missing-redir case answers with the explicit 400 as designed (the upload itself succeeded, name and version render) |
| Release round (12.12.2026 night): S-134 on -O2 | verified - both timing classes at ~1.10 s, 8 ms difference; the constant-time property survives the optimizer (the release-proof the AM335x entry demanded) |
| Release round: S-078 pool gate | verified - serve-after-release 1471 ms, now under the original AM335x 3 s threshold |
| Release round: S-140 regression | verified - the upfw name read carries unchanged through the bounded wait |
| Release round: wave5 smoke | 1/6 - NOT a build problem: the probe displaced its own session via its raw-TLS control request (S-141); the failed run doubles as the S-141 live proof |

Note on the s065 three-user matrix: the admin path, the deny-by-default cases and the S-010 session gate are verified; the non-admin denial cases need the accounts (guest/user1/user2 do not exist on the fresh MCX yet - owner action, then re-run).

## 8. Baselines (for future comparisons)

Task peaks after the full probe suite (stat_stack.cgi, 12.12.2026): WebClientTls 5448/6144 (696 free), IPRX-1 1952/3072 (1120 free), IP 1928/2048 (  120 free - watch item  ), SNTPClient 568/768 (200 free - watch item), StartTask 2272/4096, SD0-FS 532/1536. Timing: TLS request round trip ~1.55 s, login ~3.74 s, TLS pool 4 slots.
Release baselines (12.12.2026 night, -O2): login 1.0 s (was 3.74 s), page fetch 0.40 s, S-134 classes ~1.10 s; stack peaks: WebClientTls 3768/6144 (2376 free), IPRX 1808/3072, IP 1432/2048 (616 free - the Debug watch item dissolves), SNTPClient 444/768. The Debug values remain the conservative baseline.

## 9. Pending owner items

1.   S-135 and S-136 done and verified   (12.12.2026 night, on the rebuilt image - see section 7). Leftover on the SD until the planned cleanup: SD0:/etc/fw2.bin (the harmless proof image). Remaining from the round: the S-139 defensive-clamp decision. The S-140 on-target regression is done (verified on the rebuilt image, 12.12.2026 night).
2.   S-139   defensive clamp in the MCX ethernetif (one line) + the 30-second MAX-FL register check under the debugger.
3.   User matrix: done (12.12.2026 night) - guest/user1/user2 created on the MCX, the s065 probe re-run in all three roles (three-user permission matrix verified).
4.   AM335x bench re-verification list (the code is already in the AM335x tree): **done 13.12.2026** - S-138 live 14/14 with the new archived probe `wbt-archive/s138-no-redir-400-probe.ps1` (eight argument-less 400s plus the with-redir guards: time_set/time_zone_set reject redir-only bodies, upgrade no-buffer redirects to redir_err without activating), the tier-4 redirect-target asserts added to the s065 probe (admin run 8/8), wave 5 re-run 6/6. Audit item 49; the same round booked the S-144 with-redir zero-apply gap (low, open).
5.   S-044   (talmem canaries) after the bring-up per the 12.12.2026 decision - **done 13.12.2026**: implemented per the design plan, talmem.c byte-identical between the trees (`tal_frdmn947` here). The AM335x verification round is complete in both builds (13.12.2026, audit items 52+54: soak 440/440 + pool delta 0, mDNS/LLMNR 8/8, console corruption proof via the case 'y' hook, and the release reset check - immediate reset into the ROM bootloader); the MCX round is done too (13.12.2026, audit item 55: the owner-ported 'y' hook proves the halt in the branch, soak 440/440 + pool delta 0, mDNS 8/8 on the first run, new MCX baselines); the MCX release reset check is verified as well (13.12.2026, audit item 56 - the trampled canary resets the Release target immediately). S-044 is fully closed on both platforms.
6. Watch items (both survived the full suite, no action taken): IP task 120 B free, SNTPClient 200 B free - a cheap +512 B each in a maintenance pass if desired.
7. Hygiene: delete the ENET-driver file named mod_cgi_func.c in uhttp/addon (both trees, not compiled); the ChangePass WebSidLoginBlocked no-response path (S-138 registry note, next sweep).
8.   S-141/S-142 decided (12.12.2026, owner)  : S-142 fixed (priority eviction in FindSIDEntry, both trees, MCX live regression 10/10 no-false-eviction on the rebuilt image; an AM335x ride-along is possible with the next rebuild); S-141 accepted as a documented limitation (the decoupling stays a design package for NAT multi-user).

    EOF    

