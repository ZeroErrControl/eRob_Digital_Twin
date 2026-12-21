# GCAN-212 Setup & Integration

GCAN-212 is an Ethernet TCP-to-CAN gateway: host wired NIC → GCAN-212 → CAN1 → joint. It is **not** an EtherCAT adapter — never run EtherCAT discovery on this Ethernet link. Windows + USB-CAN continues to use the `ecan` interface; the `gcan212` interface works on both Windows and macOS (macOS has not yet been verified on live hardware).

V2.1.0-rc3 adds [Single-Joint Dual-Interface Assisted Identity Read](../ethercat/references/communication.md#optional-can-identity-read) for scenarios where standard CoE returns only generic names and both EtherCAT and CAN cables are wired to the same confirmed unique joint. Stop any existing EtherCAT master first; the tool anchors on live CoE fields and issues six fixed read-only vendor CAN queries to retrieve full model, SN, and `LoadEncRes`. It is strictly read-only and never accepts `--gcan-allow-control`; existing CANopen rules remain unchanged. This assisted branch has been verified offline only, and live macOS hardware testing is pending.

## 1. Read-Only by Default; Per-Command Control Unlock

- **Default read-only mode**: permits `gateway-probe`, `discover`, `identity-state`, `identity`, `monitor`, `inspect`, and `state read`. Standard paths upload only readable integer objects and identity strings defined in the public EDS, with bounded segmented-upload length and segment limits. When a single connected joint is confirmed, `inspect --single-joint` appends strictly ordered, time-bounded vendor identity and parameter queries (sending only whitelisted 2/4-byte requests); see [Vendor Identity Read](../canopen/references/legacy_identity.md). None of these paths write objects or change NMT state.
- **Control mode**: writes, motion, stop, disable, fault reset, save, PDO configuration, and `capture` require explicitly adding `--gcan-allow-control` to **every** command — only after identity and wiring are verified and operator approval is obtained. The flag applies to that single invocation only and is never persisted as a default. Reading objects outside the read-only whitelist (such as current feedback) also requires `--gcan-allow-control`.
- Malformed frames, disconnects, or partial sends terminate the connection without automatic reconnect or resend. This toolkit is not an emergency-stop device; handle site emergencies according to local safety procedures.

## 2. Gateway Addressing Schemes

| Scheme | Setup | Host Configuration |
|---|---|---|
| Recommended: pre-configured `169.254.212.10/16` | With supervisor approval, pre-configure the gateway IP using the manufacturer's tool (`CANet-Wifi-Config-V5`) | Leave the wired NIC on automatic IP (DHCP); on a direct link without DHCP, Windows auto-assigns `169.254.x.x` within ~1 minute and macOS self-assigns `169.254.x.x` on the same subnet — **no host network changes required** |
| Factory default `192.168.1.10` | Leave gateway unchanged | With user approval, configure a temporary static IP on the wired NIC (requires admin privileges) and revert to DHCP after testing. Follow the `setup_guide` printed by `gateway-check`; the tool only prints instructions and never modifies host network settings |

`169.254.212.10` is a project convention that has not yet been validated on a physical gateway — always verify the gateway's actual IP configuration. Even if Wi-Fi overlaps the gateway subnet, the toolkit never selects Wi-Fi and reports the overlap in `warnings` / `other_covering`.

## 3. Step-by-Step Procedure

```text
python scripts/zeroerr.py selfcheck --gateway 169.254.212.10
python scripts/zeroerr.py gateway-check --gateway 169.254.212.10
python scripts/zeroerr.py gateway-check --gateway 192.168.1.10:4001 --gateway-channel 1 --no-connect
```

`gateway-check` performs a read-only inspection of local wired NICs, identifies a unique wired address on the gateway's subnet, and performs a zero-payload TCP connect check over that NIC (skipped with `--no-connect`). `changes_made` is always `false`. When the port is omitted, it defaults to `4001` (factory default for CAN1; CAN2 is `4002`). Exit code is `0` only when `status` is `ready`.

| `status` | Meaning & Next Step |
|---|---|
| `ready` | Found a unique usable wired address (TCP test passed or skipped); run `next_command_text` (`gateway-probe` populated with the actual local address and interface index) |
| `no_wired_link` | No active wired NIC link; follow `setup_guide` to check cable, gateway power, and NIC enable state |
| `no_matching_address` | No wired NIC address matches the gateway subnet; under `169.254`, wait for link-local assignment and re-run; under factory IP, apply the temporary static IP from `setup_guide` |
| `ambiguous` | Multiple wired NICs match; unplug unused cables or pick one entry from `wired_matches` and run its suggested command |
| `unreachable` | Address matches but TCP connection failed; verify gateway IP, port, TCP Server mode, and close any other process holding that channel (each channel accepts only one TCP connection) |
| `environment_error` | Failed to query local NIC information |

Next steps (example Node IDs `1–3`; substitute actual IDs):

```text
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 gateway-probe
python scripts/zeroerr.py detect --can-interface gcan212 --can-channel 169.254.212.10:4001 --can-gateway-channel 1 --can-candidates 1-64
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-ids 1,2,3 identity --expect-count 3 --labels 1=J1,2=J2,3=J3 --observe-seconds 10
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --can-id 1 monitor --seconds 10 --interval-ms 100
python scripts/zeroerr.py canopen --interface gcan212 --channel 169.254.212.10:4001 --gcan-allow-control --can-id 1 move-wait --target 4369 --relative --speed 2913 --accel 2913 --decel 2913 --position-window 728 --stable-seconds 1 --wait-timeout 10 --after stop
```

- When `--local-address` is omitted (or set to `auto`), the tool queries local NICs read-only and automatically picks the unique wired address reaching the gateway, recording details in `gcan_binding` (`local_address`, `interface_index`, `interface_name`, `method`, `candidates`, `warnings`). If zero or multiple candidates match, it fails and recommends running `gateway-check`. When both `--local-address auto` and `--interface-index N` are passed, the auto-selected index must equal `N`.
- Auto-selection inspects each address's own subnet prefix and cannot detect `/32 + separate route` setups; in that case, explicitly pass `--local-address <local_ipv4> --interface-index <if_index>` (obtain the index from `gateway-check`'s `wired_interfaces` or read-only OS commands — never copy indices from another machine).
- A successful `gateway-probe` proves only TCP connectivity and packet framing, not joint responsiveness; `serial_suffix` is the tail of the gateway's serial number, not the joint's. `detect`'s `scan_complete: true` indicates only that the scan finished, not that nodes were found.
- Standard `identity` returns per-node identity, state, and a mapping table; if the count mismatches `--expect-count`, `ok: false`. `full_joint_model` defaults to `null` because the public EDS lacks full model strings and reliable `ProductCode` mappings. When respective preconditions are met, use [Vendor Full Identity Read](../canopen/references/full_identity_and_pdo.md) or [Dual-Interface Assisted Identity Read](../ethercat/references/communication.md#optional-can-identity-read) to obtain model, SN, and `LoadEncRes`; a `null` standard field does not mean optional paths cannot read it. If optional reads also fail, keep fields unknown and verify with the manufacturer.
- CAN bitrate is controlled by gateway settings — `--bitrate` has no effect on GCAN-212 (`can_bitrate: null`). Verify via the manufacturer's configuration tool that CAN1 bitrate matches the joint; never reset the gateway or alter joint parameters simply because nodes do not respond.

## 4. Layer-by-Layer Troubleshooting

| Result | Meaning & Next Step |
|---|---|
| Local source address does not belong to specified interface | Parameter or NIC mismatch caught prior to connecting; run `gateway-check` first |
| Network unreachable / `10051` | Specified interface lacks an IPv4 route to the gateway; fix local NIC setup rather than routing over Wi-Fi |
| Connection refused / immediate disconnect | Verify gateway IP, TCP Server mode, port, and ensure no other client occupies the channel |
| TCP connected, no valid status notification or CAN records | Proves TCP connection only; check notification settings and active device protocol — no CAN reads were sent |
| Status notifications normal, all nodes unresponsive | Check CAN bitrate, wiring, power supply, termination resistors, and Node ID range — do not immediately conclude hardware failure |
| Partial object read failures | Preserve object indices, raw responses, and errors; compare against firmware version and public dictionary |
| "GCAN-212 is read-only by default; rejected before connecting" | Command requires control mode; after verifying identity/wiring and obtaining operator approval, add `--gcan-allow-control` |

## 5. Field Test Notes & Verification Boundaries

On 2026-10-20, an early Windows direct-link test verified TCP connectivity and CAN1 status notifications while CANopen scanning received no valid node replies. Later the same day, after authorized reconfiguration of CAN1 to 1 Mbps and saving, vendor custom-CAN queries read an 80H100 prototype's model and status, and power-cycling confirmed bitrate persistence. That log also noted a model-field/firmware-protocol mismatch and an initialization alarm whose root cause was left unresolved without modifying firmware or clearing faults. Early non-response cannot be generalized to mean all subsequent reads fail, nor does a Windows custom-CAN read substitute for CANopen, macOS, or motion acceptance.

The new GCAN dual-interface assisted identity path remains offline-verified only. Scenarios still awaiting live hardware verification include real macOS connections, CANopen control commands over GCAN-212, live `gateway-check` TCP tests against a physical gateway, live `--local-address auto` binding, and actual SDO polling rates. Offline tests cover frame codecs, TCP fragmentation/coalescing, read windows, interface binding constraints, and legacy regressions, and cannot be replaced by the historical Windows custom-CAN read. This assisted entry never modifies gateway configuration.

## 6. References

- GCAN official *GCAN-212 User Manual* V3.11: §4 Configuration, §5.5 Status Notifications, Appendix A Data Stream Format. [Official Download Page](https://www.gcan.com.cn/1d49/c5ae/db4c/e37b). Factory defaults: IP `192.168.1.10`, TCP Server, CAN1 port `4001` (CAN2 `4002`), CAN bitrate `250 kbps` (actual units may have been reconfigured — always verify).
- Windows interface binding: [IP_UNICAST_IF](https://learn.microsoft.com/en-us/windows/win32/winsock/ipproto-ip-socket-options). macOS interface binding: [Apple IP_BOUND_IF definition](https://github.com/apple-oss-distributions/xnu/blob/main/bsd/netinet/in.h). `169.254.0.0/16` link-local addressing: [RFC 3927](https://www.rfc-editor.org/rfc/rfc3927).
- Joint fields use `ZeroErr Driver_V1.5.eds`.
