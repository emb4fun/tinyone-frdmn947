# S-143 Design Document: Security Event Logging via Remote Syslog

**Owner decision (13.12.2026):** the A09 observability gap (no security event log - the honest gap of the OWASP Top 10:2025 mapping, report section 11.2) is answered by remote syslog. The firmware already carries a complete but dormant RFC 3164 client; this document is the activation design. The client's latent defects are fixed (S-101, same day), so activation has no code precondition left. Activation itself is a product decision - this document and the S-143 registry entry are the deliverable; the example/bench build stays dormant by default.

## 1. Current Situation

* The device keeps **no security event log**. The stat pages (`stat_mem.cgi`, `stat_task.cgi`, `cpuload.cgi`) are diagnostics for the operator, not alerting; nothing survives a reset, nothing leaves the device.
* The OWASP Top 10:2025 mapping (report section 11.2) names A09 "Security Logging and Alerting Failures" as the one category with no dedicated finding - the gap this design closes.
* The firmware carries a **complete, dormant RFC 3164 UDP syslog client** (`ipapi/src/ip_syslog.c`):
  * `IP_SYSL_ServerSet(iface, addr)` - sets the server, creates the semaphore and the UDP socket
  * `IP_SYSL_Output(iface, priority, tag, fmt, ...)` - full RFC 3164 frame: `<PRI>Mmm dd hh:mm:ss host tag: msg`, device-side timestamp, thread-safe over one static 1 KB buffer
  * `IP_SYSL_Printf(iface, fmt, ...)` - the simplified INFO/USER variant (the owner's old "printf without a terminal" from a bench experiment - the client's origin)
  * Config slot `ETC_IP_SYSLOG` in `etc.h`/`etc.c`: the server address is parsed from the etc-configuration at boot into `IPAddrTable[ETC_IP_SYSLOG]` - but the boot code never hands it to `IP_SYSL_ServerSet`, and no event call sites exist. The client is compiled in (`IP_DEFAULT_OPT_SYSL=1`) and idle: `SyslogServer` stays 0, every output call is a no-op.
* **S-101 (fixed 13.12.2026):** the dormant client carried the S-090-class defects - the unbounded caller tag whose would-be length could underflow the final `vsnprintf` size argument (the negative-size write, QFN01-053), the unclamped send lengths in both paths (read-side OOB into the UDP frame), no control-character scrub (log injection), and a broken `rc` contract. All closed; the file is byte-identical in both trees.

## 2. Requirements

* **No new inbound attack surface.** The client is outbound-only (one UDP socket, `sendto`); no listener is opened. The activation must not change that.
* **No secrets in events.** Event content is readable by a LAN attacker by design (UDP, unauthenticated); the event catalog therefore carries only identity hints (username as sent, source IP, event class) - never passwords, session IDs, TOTP seeds, reset codes or PSK material.
* **Tamper-awareness over tamper-resistance.** Plain UDP syslog cannot be made unforgeable on this device; the design instead makes suppression and forgery *detectable* on the server (sequence numbers, heartbeat) and documents the residue honestly.
* **Negligible RAM.** The 1 KB static buffer plus the socket already exist in the compiled image; the activation adds no pools (relevant for the 512 KB MCX-N947 target).
* **No self-DoS.** Event emission runs on the hot paths (login attempts); the client-side rate limit bounds the cost of attacker-driven event floods.
* **Consistent with the accepted design decisions:** S-141 (session displacement) and S-091 (console) are documented premises - the event log is the observability layer on top of them, not a change to them.
* **The watchdog stays S-058's job.** Logging observes, the watchdog recovers; the heartbeat is the bridge (its absence is the outage signal).

## 3. Why remote, not local

* **Off-device evidence:** an attacker who takes over the device can wipe local state; the remote log survives.
* **No flash wear:** a local append-log on the SD card would burn write cycles on every login attempt - an attacker can accelerate that (DoS-by-wear).
* **No new filesystem trust:** the local storage path (SD card) is attacker-replaceable in the threat model (S-013, S-041); a remote collector is not.
* **Cost:** ~0 lines of storage code; the client already exists.
* A **small RAM ring buffer** (`tal_MISCRing`, after S-055's fix) for the last N events can be added later for console triage - optional, not part of the activation minimum.

## 4. Activation Design

### 4.1 Boot wiring (the one line that makes it live)

At init, after `etc_Init()` and once the interface is up: read `IPAddrTable[ETC_IP_SYSLOG]` and call `IP_SYSL_ServerSet(0, addr)` when nonzero. The etc-configuration stays the single source of the server address; the web `net_set` path (admin tier, live-verified in the S-065 three-user matrix) is the only way to change it at runtime. **Never TNP:** TNP reconfiguration is accepted unauthenticated under S-015 - a TNP-settable syslog server would let the attacker redirect the audit trail off-site.

### 4.2 Event catalog (facility `SYSL_FAC_AUTH` for security, `SYSL_FAC_DAEMON` for operational)

| Event | Severity | Content (no secrets) |
|---|---|---|
| Login success | NOTICE | username, source IP |
| Login failure | WARNING | attempted name (as sent, scrubbed), source IP |
| Lockout trip | NOTICE | source IP, the 60 s block |
| Permission denial (403) | NOTICE | username, tier-required CGI name, source IP |
| Session displacement (S-141 observable) | INFO | source IP, kicked session note |
| Session table full (S-142 observable) | WARNING | table pressure, rejected source IP |
| Upload/update start and finish | NOTICE | filename (scrubbed), slot, result class |
| Fatal-error policy triggered (S-056) | CRIT (best effort, before halt/reset) | `__FILE__`/`__LINE__` |
| Heartbeat | INFO | uptime, free-heap watermark |

The S-141 and S-142 rows are the design's quiet payoff: the two accepted/known session-model behaviours become *visible* to the operator instead of silent.

### 4.3 Sequence number and gap detection

Every message carries a monotonically increasing 16-bit sequence (`seq=N` appended to the message field). The collector alarms on gaps: a gap means the device sent an event the network lost - or an attacker suppressed it. Suppression by a LAN attacker is thereby detectable in the aggregate, even though individual messages remain forgeable.

### 4.4 Heartbeat (the S-058 observability twin)

One INFO heartbeat per minute (uptime + free-heap watermark doubles as a leak indicator). The collector alarms when it stops: the S-058 class (deadlock, endless exception loop) becomes an *observed outage* within minutes instead of a silent hang until the next manual contact. When S-058 (watchdog) ships, the pair closes the loop: the watchdog recovers the device, the heartbeat gap proves it happened and roughly when.

### 4.5 Rate limit

Per-event-class token bucket in the client wrapper (e.g. 5 login-failure events per 60 s, then aggregate: "further events suppressed (n)"). Bounds: CPU on the hot path, semaphore hold time, and collector noise under brute-force waves (the S-009 lockout already caps the damage; the rate limit caps the log volume).

### 4.6 Timestamps

The device stamps RFC 3164 local time as today (S-034 caveat: SNTP is unauthenticated, an attacker can skew device time). The collector therefore stamps its own receive time and treats the device timestamp as advisory. This is documented, not fixed - an authenticated time source is a separate product decision.

## 5. The TLS option (RFC 5425, syslog over TLS)

* **What it closes:** on-path reading and message forgery/replay - the collector can authenticate the device and the events cryptographically. With a real TLS port (6514), the A09 story becomes "authenticated channel to a trusted collector".
* **What it does not close:** suppression (the attacker can still drop packets - heartbeat/sequence stay mandatory) and the compromise case (a taken-over device signs its own lies; only a hardened collector plus host attestation would go further, out of scope).
* **Cost on this platform:** one more TLS client instance (a TLS client exists in the stack - the S-137 stack-sizing context; budget a similar stack again), the certificate story rides on the existing chain handling (S-059/S-060 fixed the ELCA chain bounds), and the config needs a port/trust entry.
* **Recommendation:** UDP (RFC 3164/5426) for the bench and the example build - the honest limitations documented in this file; RFC 5425 as the **production option** for products with a real collector infrastructure. The client API does not change between the two - the transport swap is behind `SendData`.

## 6. Honest limitations (documented, not fixed)

* Plain UDP syslog on this LAN threat model is **readable, forgeable, suppressible and replayable**. Mitigations: no secrets in events (4.2), sequence gap detection (4.3), heartbeat absence detection (4.4) - but a determined on-path attacker can still inject plausible noise. TLS (section 5) is the answer for products that need more.
* Detection is at emit time, not write time; the event log records what the device did, not what the attacker did to it.
* Device timestamps are advisory (4.6).
* The collector becomes part of the security story: it must be on a hardened host, and its own compromise voids the guarantees (standard SIEM reality).

## 7. Verification Plan (when a product activates)

1. **Truncation regression (the S-101 class):** emit an event with an oversized format result (a >1 KB message and a >1 KB tag) - the received frames must be exactly buffer-sized, never longer (the pre-fix code would have sent OOB bytes; a listener with a strict frame-length check catches any regression).
2. **Sanitization regression:** emit events containing CR/LF/ESC in the username field (a crafted login attempt) - the collector must receive exactly one line per event.
3. **Boot wiring:** set `ETC_IP_SYSLOG`, reboot - the first heartbeat must arrive without any web interaction.
4. **Admin gating:** as guest/user1, attempt to change the syslog server via `net_set` - denied 303/403 per the S-065 matrix; via TNP - not implemented (must stay so).
5. **Heartbeat/sequence:** run the collector for 10 minutes - exactly 10 heartbeats, monotonically increasing sequence, zero gaps.
6. **Rate limit:** 20 wrong logins in a burst - bounded failure events plus one aggregate line, no event flood.

## 8. Open Decisions (for the product activation call)

| # | Question | Recommendation |
|---|---|---|
| 1 | Activation default for the example build | Off (dormant as today; a product decides per section 10.3 of the report) |
| 2 | Heartbeat interval | 60 s (outage visibility in minutes, negligible traffic) |
| 3 | Sequence number placement | `seq=N` suffix in the message field (RFC 3164-compatible, collector-regex-friendly) |
| 4 | Rate-limit parameters | 5 per 60 s per class, then aggregate lines |
| 5 | Transport for products | UDP for bench, RFC 5425 TLS as the production option |
| 6 | Local RAM ring (console triage) | Optional follow-up via `tal_MISCRing` after S-055 - not in the activation minimum |
| 7 | Authenticated time source | Separate product decision (S-034 successor); collector stamps receive time meanwhile |

## 9. Non-Goals / Remains Untouched

* The watchdog and exception-handler reset - S-058's own work package (the heartbeat observes, it does not recover).
* The session model (S-141) and its capacity (S-010/S-142) - the events make them visible, not different.
* The TNP mechanism (S-015 accepted) - but the syslog server address must never become TNP-settable (section 4.1).
* A local persistent log on the SD card - rejected in section 3.
* The 2038-fragile `time_t` cast - platform-wide residual, documented under S-101.