// ⚠️  GENERATED FILE — DO NOT EDIT BY HAND.
//
// Source of truth:
//   rob_box_core.bridge_protocol of the dialog core package
//   (rob-box-dialog-core, pinned in docker/sound/voice_assistant/Dockerfile)
//
// Regenerate with:
//   bash scripts/testing/install_dialog_core.sh  # the pinned core
//   python tools/gen_bridge_protocol_ts.py
//
// Detect drift in CI with:
//   python tools/gen_bridge_protocol_ts.py --check
// (.github/workflows/G-Bridge-Protocol-Drift.yml)
//
// Hand-written parts of ``messages.ts`` import from this file; this file
// must NEVER be edited to fix a server contract bug — instead fix the
// catalog in the core, tag it, bump the pin and re-run the generator
// (ADR-0080 §2.2, #4932).

// JSON_CMD — client → server (meta-quest-api.md §5)
  export interface PingCmd {
    cmd: "ping";
    ts_ms: number;
  }
  export interface StreamListCmd {
    cmd: "stream_list";
    ts_ms: number;
  }
  export interface StreamSelectCmd {
    cmd: "stream_select";
    ts_ms: number;
    topic: string;
  }
  export interface TeleopTwistCmd {
    cmd: "teleop_twist";
    ts_ms: number;
    seq?: number;
    linear: {
      x: number;
      y: number;
      z: number;
    };
    angular: {
      x: number;
      y: number;
      z: number;
    };
    deadman: boolean;
  }
  export interface TeleopHeartbeatCmd {
    cmd: "teleop_heartbeat";
    ts_ms: number;
    seq: number;
  }
  export interface StopEmergencyCmd {
    cmd: "stop_emergency";
    ts_ms: number;
    source?: "controller_b" | "ui_button" | "client_lost";
  }
  export interface ResetEmergencyCmd {
    cmd: "reset_emergency";
    ts_ms: number;
    stop_id: string;
  }
  export interface VoicePttStartCmd {
    cmd: "voice_ptt_start";
    ts_ms: number;
    client_id?: string;
    mode?: "radio" | "robot_voice";
  }
  export interface VoicePttStopCmd {
    cmd: "voice_ptt_stop";
    ts_ms: number;
    mode?: "radio" | "robot_voice";
  }
  export interface VoiceModeCmd {
    cmd: "voice_mode";
    ts_ms: number;
    mode: "off" | "passthrough" | "ttts_proxy" | "stt_llm" | "llm_formalize";
  }
  export interface VoiceListenStartCmd {
    cmd: "voice_listen_start";
    ts_ms: number;
  }
  export interface VoiceListenStopCmd {
    cmd: "voice_listen_stop";
    ts_ms: number;
  }
  export interface SupervisorSetModeCmd {
    cmd: "supervisor_set_mode";
    ts_ms: number;
    client_id: string;
    mode: "off" | "telegram_active" | "avatar_present" | "mixed" | "teleop_only" | "voice_only";
  }
  export interface SupervisorAcquireFloorCmd {
    cmd: "supervisor_acquire_floor";
    ts_ms: number;
    client_id: string;
    floor: "teleop" | "voice";
  }
  export interface SupervisorReleaseFloorCmd {
    cmd: "supervisor_release_floor";
    ts_ms: number;
    client_id: string;
    floor: "teleop" | "voice";
  }
  export interface SupervisorGetStateCmd {
    cmd: "supervisor_get_state";
    ts_ms: number;
  }
  export interface ListVoicesCmd {
    cmd: "list_voices";
    ts_ms: number;
  }
  export interface SetVoiceCmd {
    cmd: "set_voice";
    ts_ms: number;
    voice_id?: string;
    preset?: "standard" | "friendly" | "authoritative" | "whisper" | "technical" | "street" | "caveman" | "business" | "philosopher" | "lenin";
    language?: "ru" | "en";
    agent?: "personality" | "operator";
  }
  export interface VoicePipelineCmd {
    cmd: "voice_pipeline";
    ts_ms: number;
    llm_enabled?: boolean;
    preset?: string;
    language?: "ru" | "en" | "fr" | "de" | "zh" | "hi";
  }
  export interface PreviewVoiceCmd {
    cmd: "preview_voice";
    ts_ms: number;
    voice_id: string;
    text: string;
    request_id: string;
  }
  export interface AvatarSetModeCmd {
    cmd: "avatar_set_mode";
    ts_ms: number;
    mode: string;
    reason?: string;
  }
  export interface AvatarAcquireFloorCmd {
    cmd: "avatar_acquire_floor";
    ts_ms: number;
    kind: string;
  }
  export interface AvatarReleaseFloorCmd {
    cmd: "avatar_release_floor";
    ts_ms: number;
    kind: string;
  }
  export interface SetPanelTopicCmd {
    cmd: "set_panel_topic";
    ts_ms: number;
    panel_id: string;
    topic: string;
  }
  export interface UiButtonCmd {
    cmd: "ui_button";
    ts_ms: number;
    button: string;
    press: boolean;
  }
  export interface AdminLogsCmd {
    cmd: "admin_logs";
    ts_ms: number;
    service: "dialog_node" | "rob_box_quest" | "all";
    tail?: number;
    follow?: boolean;
  }
  export interface AdminLogsStopCmd {
    cmd: "admin_logs_stop";
    ts_ms: number;
  }
  export interface NavGoalCmd {
    cmd: "nav_goal";
    ts_ms: number;
    seq: number;
    x: number;
    y: number;
    yaw: number;
    frame: "map";
  }
  export interface NavCancelCmd {
    cmd: "nav_cancel";
    ts_ms: number;
  }
  export interface DockCmd {
    cmd: "dock";
    ts_ms: number;
    seq: number;
    action: "dock" | "undock";
  }
  export interface DockCancelCmd {
    cmd: "dock_cancel";
    ts_ms: number;
  }
  export interface ClientReportCmd {
    cmd: "client_report";
    ts_ms: number;
    window_ms: number;
    xr: boolean;
    frames: number;
    frame_p50_ms: number;
    frame_p95_ms: number;
    frame_max_ms: number;
    long_frames: number;
    stray_frames: number;
    render_p50_ms: number;
    render_p95_ms: number;
    render_max_ms: number;
    uploads: number;
    late_uploads: number;
    upload_bytes: number;
    worst_upload_bytes: number;
    ping_gap_max_ms: number;
    rtt_p50_ms?: number;
    rtt_max_ms?: number;
    xr_rate_hz?: number;
    foveation?: number;
    fb_width?: number;
    fb_height?: number;
    heap_mb?: number;
    visibility?: "visible" | "visible-blurred" | "hidden";
    errors?: number;
    reconnects?: number;
    programs?: number;
  }
  export interface ClientJournalCmd {
    cmd: "client_journal";
    ts_ms: number;
    entries: Array<string>;
  }
  export interface FaceListCmd {
    cmd: "face_list";
    ts_ms: number;
    filter?: "today" | "all" | "unnamed" | "candidates";
    offset?: number;
  }
  export interface FacePhotoCmd {
    cmd: "face_photo";
    ts_ms: number;
    person_id: string;
  }
  export interface FaceMergeCmd {
    cmd: "face_merge";
    ts_ms: number;
    target_id: string;
    source_ids: Array<string>;
  }

// JSON_EVENT — server → client (meta-quest-api.md §6)
  export interface EmergencyLockEvent {
    type: "emergency_lock";
    active: boolean;
    stop_id: string;
    owner: string;
    reason?: string;
  }
  export interface SubscribeAckEvent {
    type: "subscribe_ack";
    topic: string;
    stream_id: number;
    quality: string;
    kind?: string;
    max_hz?: number;
    max_width?: number;
  }
  export interface SubscribeNackEvent {
    type: "subscribe_nack";
    topic: string;
    reason: string;
  }
  export interface HeartbeatEvent {
    type: "heartbeat";
    ts_ms: number;
  }
  export interface PingEvent {
    type: "ping";
    ts_ms: number;
    nonce?: string;
  }
  export interface PongEvent {
    type: "pong";
    ts_ms: number;
    nonce?: string;
  }
  export interface StreamListEvent {
    type: "stream_list";
    topics: Array<string>;
    ts_ms: number;
  }
  export interface StreamSelectAckEvent {
    type: "stream_select_ack";
    topic: string;
    stream_id?: number;
    kind?: string;
  }
  export interface VoiceStateEvent {
    type: "voice_state";
    state: "idle" | "listening" | "thinking" | "speaking" | "denied";
    ts_ms: number;
    utterance_id?: string;
    holder_id?: string;
    detail?: string;
  }
  export interface VoiceModeAckEvent {
    type: "voice_mode_ack";
    mode: string;
    ts_ms: number;
  }
  export interface VoiceListenAckEvent {
    type: "voice_listen_ack";
    active: boolean;
    ts_ms: number;
  }
  export interface FaceListEvent {
    type: "face_list";
    ok: boolean;
    reason?: string;
    filter: string;
    people: Array<Record<string, unknown>>;
    total?: number;
    shown?: number;
    offset?: number;
    groups?: number;
    ts_ms: number;
  }
  export interface FacePhotoEvent {
    type: "face_photo";
    ok: boolean;
    reason?: string;
    person_id: string;
    name?: string;
    jpeg_b64?: string;
    ts_ms: number;
  }
  export interface FaceMergeEvent {
    type: "face_merge";
    ok: boolean;
    reason?: string;
    target_id: string;
    merged?: number;
    name?: string;
    merged_ids?: Array<string>;
    ts_ms: number;
  }
  export interface VoiceListEvent {
    type: "voice_list";
    voices: Array<"VoiceInfo">;
    active_provider?: string;
    active_voice?: string;
    operator_voice?: string;
    error?: string;
    ts_ms: number;
  }
  export interface VoiceSetAckEvent {
    type: "voice_set_ack";
    voice_id: string;
    preset: string;
    language: string;
    agent?: "personality" | "operator";
    ts_ms: number;
  }
  export interface VoiceSetNackEvent {
    type: "voice_set_nack";
    voice_id?: string;
    preset?: string;
    language?: string;
    reason: string;
    available?: Array<string>;
    agent?: "personality" | "operator";
    ts_ms: number;
  }
  export interface VoicePipelineAckEvent {
    type: "voice_pipeline_ack";
    ts_ms: number;
  }
  export interface VoicePipelineNackEvent {
    type: "voice_pipeline_nack";
    reason: string;
    ts_ms: number;
  }
  export interface PreviewVoiceAudioEvent {
    type: "preview_voice_audio";
    request_id: string;
    format: "mp3" | "opus" | "wav";
    content_type: string;
    seq: number;
    total: number;
    ts_ms: number;
  }
  export interface PreviewVoiceDoneEvent {
    type: "preview_voice_done";
    request_id: string;
    ts_ms: number;
  }
  export interface PreviewVoiceErrorEvent {
    type: "preview_voice_error";
    request_id: string;
    reason: string;
    ts_ms: number;
  }
  export interface SupervisorStateEvent {
    type: "supervisor_state";
    state: Record<string, unknown>;
    ts_ms: number;
  }
  export interface SafetyStopEvent {
    type: "safety_stop";
    reason: "controller_b" | "client_lost";
    ts_ms: number;
  }
  export interface RobotAlertEvent {
    type: "robot_alert";
    code: string;
    level: "warn" | "error" | "info";
    active?: boolean;
    args?: Record<string, unknown>;
    ts_ms: number;
  }
  export interface FloorLostEvent {
    type: "floor_lost";
    floor: "teleop" | "voice";
    reason?: string;
    ts_ms: number;
  }
  export interface ArbiterSilentEvent {
    type: "arbiter_silent";
    silent_ms: number;
    ts_ms: number;
  }
  export interface AdminLogsChunkEvent {
    type: "admin_logs_chunk";
    service: "dialog_node" | "rob_box_quest" | "all";
    lines: Array<string>;
    ts_ms: number;
  }
  export interface AdminLogsEndEvent {
    type: "admin_logs_end";
    service: string;
    ts_ms: number;
  }
  export interface NavGoalAckEvent {
    type: "nav_goal_ack";
    seq: number;
    ts_ms: number;
  }
  export interface NavGoalNackEvent {
    type: "nav_goal_nack";
    seq?: number;
    reason: string;
    ts_ms: number;
  }
  export interface NavStatusEvent {
    type: "nav_status";
    state: "accepted" | "rejected" | "active" | "succeeded" | "aborted" | "canceled";
    seq: number;
    x: number;
    y: number;
    yaw: number;
    distance_remaining?: number;
    reason?: string;
    ts_ms: number;
  }
  export interface NavCancelAckEvent {
    type: "nav_cancel_ack";
    had_goal: boolean;
    ts_ms: number;
  }
  export interface DockAckEvent {
    type: "dock_ack";
    seq: number;
    action: "dock" | "undock";
    ts_ms: number;
  }
  export interface DockNackEvent {
    type: "dock_nack";
    seq?: number;
    reason: string;
    ts_ms: number;
  }
  export interface DockStatusEvent {
    type: "dock_status";
    state: "accepted" | "rejected" | "active" | "succeeded" | "aborted" | "canceled";
    seq: number;
    action: "dock" | "undock";
    step?: string;
    retries?: number;
    elapsed_s?: number;
    reason?: string;
    ts_ms: number;
  }
  export interface DockCancelAckEvent {
    type: "dock_cancel_ack";
    had_goal: boolean;
    ts_ms: number;
  }

/** Discriminated union — every JSON_CMD the server accepts. */
export type JsonCmdGenerated = PingCmd | StreamListCmd | StreamSelectCmd | TeleopTwistCmd | TeleopHeartbeatCmd | StopEmergencyCmd | ResetEmergencyCmd | VoicePttStartCmd | VoicePttStopCmd | VoiceModeCmd | VoiceListenStartCmd | VoiceListenStopCmd | SupervisorSetModeCmd | SupervisorAcquireFloorCmd | SupervisorReleaseFloorCmd | SupervisorGetStateCmd | ListVoicesCmd | SetVoiceCmd | VoicePipelineCmd | PreviewVoiceCmd | AvatarSetModeCmd | AvatarAcquireFloorCmd | AvatarReleaseFloorCmd | SetPanelTopicCmd | UiButtonCmd | AdminLogsCmd | AdminLogsStopCmd | NavGoalCmd | NavCancelCmd | DockCmd | DockCancelCmd | ClientReportCmd | ClientJournalCmd | FaceListCmd | FacePhotoCmd | FaceMergeCmd;

/** Discriminated union — every JSON_EVENT the server emits. */
export type JsonEventGenerated = EmergencyLockEvent | SubscribeAckEvent | SubscribeNackEvent | HeartbeatEvent | PingEvent | PongEvent | StreamListEvent | StreamSelectAckEvent | VoiceStateEvent | VoiceModeAckEvent | VoiceListenAckEvent | FaceListEvent | FacePhotoEvent | FaceMergeEvent | VoiceListEvent | VoiceSetAckEvent | VoiceSetNackEvent | VoicePipelineAckEvent | VoicePipelineNackEvent | PreviewVoiceAudioEvent | PreviewVoiceDoneEvent | PreviewVoiceErrorEvent | SupervisorStateEvent | SafetyStopEvent | RobotAlertEvent | FloorLostEvent | ArbiterSilentEvent | AdminLogsChunkEvent | AdminLogsEndEvent | NavGoalAckEvent | NavGoalNackEvent | NavStatusEvent | NavCancelAckEvent | DockAckEvent | DockNackEvent | DockStatusEvent | DockCancelAckEvent;

/** All ``cmd`` discriminant values the server knows. */
export type CommandName = "ping" | "stream_list" | "stream_select" | "teleop_twist" | "teleop_heartbeat" | "stop_emergency" | "reset_emergency" | "voice_ptt_start" | "voice_ptt_stop" | "voice_mode" | "voice_listen_start" | "voice_listen_stop" | "supervisor_set_mode" | "supervisor_acquire_floor" | "supervisor_release_floor" | "supervisor_get_state" | "list_voices" | "set_voice" | "voice_pipeline" | "preview_voice" | "avatar_set_mode" | "avatar_acquire_floor" | "avatar_release_floor" | "set_panel_topic" | "ui_button" | "admin_logs" | "admin_logs_stop" | "nav_goal" | "nav_cancel" | "dock" | "dock_cancel" | "client_report" | "client_journal" | "face_list" | "face_photo" | "face_merge";

/** All ``type`` discriminant values the server emits. */
export type EventName = "emergency_lock" | "subscribe_ack" | "subscribe_nack" | "heartbeat" | "ping" | "pong" | "stream_list" | "stream_select_ack" | "voice_state" | "voice_mode_ack" | "voice_listen_ack" | "face_list" | "face_photo" | "face_merge" | "voice_list" | "voice_set_ack" | "voice_set_nack" | "voice_pipeline_ack" | "voice_pipeline_nack" | "preview_voice_audio" | "preview_voice_done" | "preview_voice_error" | "supervisor_state" | "safety_stop" | "robot_alert" | "floor_lost" | "arbiter_silent" | "admin_logs_chunk" | "admin_logs_end" | "nav_goal_ack" | "nav_goal_nack" | "nav_status" | "nav_cancel_ack" | "dock_ack" | "dock_nack" | "dock_status" | "dock_cancel_ack";

// Catalog tuples — single source of truth for whitelists.
  export const MODES = ["off", "telegram_active", "avatar_present", "mixed", "teleop_only", "voice_only"] as const;
  export const FLOORS = ["teleop", "voice"] as const;
  export const VOICE_PRESETS = ["technical", "street", "caveman", "business", "philosopher", "lenin", "translate"] as const;
  export const VOICE_LANGUAGES = ["ru", "en", "fr", "de", "zh", "hi"] as const;
  export const SUBPROTOCOLS_OFFERED = ["v1", "v2"] as const;

  export const ERROR_CODES = ["AUTH_FAIL", "BAD_PAYLOAD", "TOPIC_UNKNOWN", "RATE_LIMIT", "PROTOCOL_VERSION", "FLOOR_HELD", "MODE_CONFLICT", "INTERNAL", "UNKNOWN_COMMAND"] as const;
