# S-002 Reset Design — Discussion Record & Design Fork

**Finding:** S-002 (see `security-review-findings.md`)
**Status:** Design discussion record — S-002 **deferred** with this record as the plan (owner decision 12.12.2026, implementation waits for the owner-sequenced slot after the Cortex-M platform work)
**Date:** 12.12.2026, owner + reviewer session, no code
**Relationship to `s-002.md`:** that document (24.11.2026, GLM-5.3) designs the **ECDSA path** completely and remains valid; its open decision 1 ("~88 characters Base64 for pasting — acceptable? Shorter codes would only be possible with the per-device secret model") is exactly the question this session worked through. This record documents the **short-code fork** and the operational requirements behind it. Both schemes sit side by side; the scheme choice is the first implementation-day decision.

---

## 1. Why the discussion happened

The owner's operational reality conflicts with the ECDSA token length: the transport to the
person at the device is often **voice and paper** (that person has a phone and a slip; the
on-site terminal has no mail; a `.sig` file or an 88-character token never survives that
channel). A **16-character speakable code** is a hard transport
requirement there, and it cannot be satisfied by a signature (see the wall in section 3).

## 2. Requirements catalogue (owner's operational world)

* R1: **No per-device credential provisioning at installation** — larger fleets in
  staggered rollouts, installer must not need support contact per device.
* R2: **No per-device credential database at the support** — the "database" must be
  determinism, not bookkeeping.
* R3: **The code must be speakable/writable** — 16 characters class, voice + paper.
* R4: **No use of the root-CA key**: it lies in escrow custody (outside the owner's
  control) → burned by operational standard. The trust anchor is the **per-customer
  signing key** (one key slot per project/customer in the owner's signing infrastructure).
* R5: **The open-source base ships without a secret** (Kerckhoffs — the S-002 lesson itself).
* R6: Two-stage offline flow, no infrastructure dependency (as today).
* The existing RF-1..RF-7 of `s-002.md` apply where compatible.

## 3. The mathematical wall (the fork analysis)

* A short typed code (16 hex = 64 bits) requires the device to **compute the expected
  value itself** → the device needs a **secret**. If the code were a function of public
  data only (nonce + public key), any attacker could compute it and the reset stays open.
* A public-key-only device requires the **full signature** to travel
  (Ed25519/ECDSA-P256 = 64 bytes = 128 hex ≈ 88 Base64 characters) — not speakable,
  and signatures cannot be truncated without breaking verification.
* **Both at once is impossible.** The fork: symmetric short code (device secret,
  speakable) vs. asymmetric long token (no device secret, paste-able).

## 4. Scheme A — ECDSA challenge-response (documented in `s-002.md`, unchanged)

Public key in the firmware (legitimately open source), vendor/slot private key only in the
support tool (offline), token = Base64(r||s) ≈ 88 characters for **pasting**, device verifies
via PSA (ECDSA/secp256r1 already active in the build). Zero per-device provisioning, zero
per-device database. **Valid wherever the support channel is mail/remote** — it fails only on
the pure voice channel (section 1). Its open decisions 1-6 remain open.

## 5. Scheme B — per-customer build-PSK, 16 speakable characters (this session)

```
Open-source base (GitHub):   RESET_PSK = empty   →  fail-closed, reset disabled
Customer build (production): PSK_customer = HMAC(slot-key, "tinyone-reset-v1")
                             (deterministic from the slot material, no new storage;
                              alternative: a fresh per-customer random in the slot record)

Reset page shows pre-auth:   DeviceID (MAC)  +  RequestCode (Nonce)
Support CLI:                 reset-code <PSK_customer> <DeviceID> <RequestCode>
                             → accepts the dashed display format, normalizes case
Reset code:                  Trunc64( HMAC-SHA256(PSK_customer, MAC[6] ‖ Nonce[8]) )
                             → 16 uppercase hex characters, no separators
Device:                      computes the same value, constant-time compare,
                             match → password reset, nonce rotates (existing behavior)
```

* INIT unchanged (the PSK comes from the **build**, not from the installer) — R1 ✓
* One PSK per customer, MAC read from the display binds the device — R2 ✓ (no database)
* 16 speakable characters — R3 ✓ · slot anchor, not the CA — R4 ✓
* Empty base = fail-closed — R5 ✓ (the S-068 pattern one level up)
* CLI: single-file C99 with inline SHA-256/HMAC (public-domain reference, ~200 lines),
  builds on MSYS2 UCRT64 (`gcc`) and Linux, zero dependencies, published on GitHub
  (holds no secret; the PSK arrives per invocation — argv, optional stdin mode later).

## 6. The MAC-binding question — OPEN decision

* Without MAC binding: `code = HMAC(PSK, nonce)` — already device-specific **through the
  nonce**, valid under the assumption "every device always shows a different nonce".
* The assumption can break when images/`user.bin` get **restored or cloned** (identical
  nonces in the field) or devices share factory defaults — a code for one device could
  then validate on another.
* Owner's deployments: hardware-RNG nonces, **no backup/restore ever existed** → the
  duplication risk did not apply there. But the open-source base may be deployed elsewhere.
* Reviewer recommendation: keep the binding (6 bytes more HMAC input, zero crypto cost,
  one more line on the display/slip). Owner lean: skeptical — his field never had the risk.
  **Decision at implementation day.**

## 7. Documented weaknesses of Scheme B (honest)

1. **Symmetric secret in the customer firmware image**: extraction (image or flash dump)
   = reset exposure for the **customer fleet**. Mitigations: operational image control,
   the accepted physical premise (S-013 / S-068 precedent), the S-009 per-IP lockout as
   the online cap. An attacker without the image cannot brute-force: the code has 64 bits
   and every guess goes through the rate-limited reset2 endpoint.
2. **No rotation without a firmware update.** Design the **NVM-override hook now**
   (an admin-GUI-set NVM PSK overrides the build constant), implement later with the
   PSK-change GUI — matches the owner's "later, not in v1" note.

## 8. Inherited obligations (either scheme, from the registry)

* Uniform errors incl. **RNG dummy request codes for unknown users** — S-007
* **Constant-time comparison** — S-104
* Equal-timing username handling in the reset path — S-134 inheritance
* reset2 feeds the per-IP lockout, reset1 does not clear it — S-009/S-025 (already fixed)
* Nonce rotation on successful reset — existing behavior, keep
* Scheme A additionally: the signature payload binds **DeviceID + nonce** (a fleet-wide
  public key without device binding would make one captured token valid everywhere);
  parameter validation discipline on any URL/file input.

## 9. What the implementation closes

S-002 (critical), S-007 (low), S-104 (low); preserves S-134 (the constant-time login).
Does **not** cover S-041 (user.bin deletion → INIT mode — a different, physical vector
with its own design).

## 10. Decision (12.12.2026)

**Deferred by the owner.** Both schemes documented side by side
(`s-002.md` = ECDSA/mail-workflow, this record = PSK/voice-workflow, hybrid A+B possible:
ECDSA as the mail path, PSK as the voice fallback — one more implementation-day decision).
S-002 moves from "open, actionable" to "deferred, with plan".

***
*Design record, no code. On implementation: update changelog.txt and set the finding
status in security-review-findings.md to "Fix implemented".*