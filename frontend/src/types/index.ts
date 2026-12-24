export interface ServoState {
  position: number | null
  goal: number | null
  temperature: number | null
  voltage: number | null
  speed: number | null
  torque: boolean | null
  moving: boolean | null
  error: string | null
}

export interface StatusResponse {
  connected: boolean
  port: string | null
  baud: number | null
  ids: number[]
  servos: Record<string, ServoState>
  teach_mode: boolean
}

export interface ConnectResponse {
  ok: boolean
  ids: number[]
}

export interface PortsResponse {
  ports: string[]
}

export interface CameraDevice {
  device: string
  name: string
}

export interface CameraDevicesResponse {
  devices: CameraDevice[]
}

export interface ScanResponse {
  found: number[]
}

export interface RecoverResponse {
  ok: boolean
  id: number
  position: number | null
}

export interface ActionRecord {
  id: string
  name: string
  locked: boolean
  is_home?: boolean
  duration_ms: number
  positions: Record<string, number>
}

export interface ActionsResponse {
  actions: ActionRecord[]
}

export interface PlayStatus {
  running: boolean
  index: number
  total: number
  stop?: boolean
  error: string | null
}

export interface PlayStartResponse {
  ok: boolean
  total: number
}

export interface SettingsResponse {
  speed_percent: number
  goal_speed: number
  serial_port: string
  serial_baud: number
  camera_device: string
  camera_resolution: string
  camera_rotation: number
  camera2_device: string
  camera2_resolution: string
  camera2_rotation: number
  ok?: boolean
}

export interface SerialSettingsResponse {
  ok: boolean
  serial_port: string
  serial_baud: number
}

export interface LlmConfigResponse {
  provider: string
  model: string
  base_url: string
  temperature: number
  max_tokens: number
  system_prompt: string
  enabled: boolean
  api_key_set: boolean
  stored: boolean
}

export interface LlmProfile {
  id: string
  name: string
  provider: string
  model: string
  base_url: string
  temperature: number
  max_tokens: number
  system_prompt: string
  enabled: boolean
  api_key_set: boolean
  api_key_masked: string
  is_active: boolean
}

export interface LlmProfilesResponse {
  ok: boolean
  active_id: string
  profiles: LlmProfile[]
  profile?: LlmProfile
}

export interface VerticalSample {
  id: number
  t2: number
  t3: number
  t4: number
  t5: number
  created_at: string
}

export interface VerticalCalibParams {
  calibrated: boolean
  a: number
  b: number
  c: number
  mae: number
}

export interface VerticalTeachingResponse {
  ok: boolean
  calibrated: boolean
  params: VerticalCalibParams
  samples: VerticalSample[]
  sample_count: number
  teach_mode: boolean
  current_servos: Record<string, number>
}

export interface TcpPose {
  x_mm: number
  y_mm: number
  z_mm: number
  pitch_deg: number
  roll_deg: number
  gripper_pct: number
  gripper_tick: number
}

export interface SocketMessage {
  type: string
  connected?: boolean
  servos?: Record<string, ServoState>
  pose?: TcpPose
  text?: string
  level?: string
}

export interface AgentExecutionStep {
  step: number
  status: string
  desc: string
  action: string
  value_mm?: number
  xyz?: { x: number; y: number; z: number }
}

export interface AgentInferResponse {
  ok: boolean
  thought: string
  target_point?: string
  gripper_point?: string
  target_object?: string
  coincided?: boolean
  commands: string[] | Array<{ action: string; value_mm?: number }>
  executed: boolean
  latency_ms: number
  execution_log: AgentExecutionStep[]
  initial_xyz: { x: number; y: number; z: number }
  final_xyz: { x: number; y: number; z: number }
  final_servos: Record<string, number>
}

export interface AgentStateResponse {
  running: boolean
  servos: Record<string, number>
  cartesian: { x: number; y: number; z: number }
  pose?: TcpPose
  gripper_open: boolean
  holding?: boolean
}

export interface AgentLoopStep {
  step: number
  tool: string
  args: Record<string, unknown>
  thought: string
  result: Record<string, unknown>
  failure_tag?: string
  xyz: { x: number; y: number; z: number }
  holding: boolean
  blocked: boolean
  latency_ms: number
  move_s?: number
  image_url?: string
  image2_url?: string
}

export interface AgentPlanStep {
  index: number
  title: string
  instruction: string
  goal_type: 'pick' | 'place' | 'cover' | 'move' | 'home'
  place_height_hint_mm?: number | null
  status: 'pending' | 'running' | 'done' | 'failed'
}

export interface AgentRunStatusResponse {
  session_id: string | null
  running: boolean
  status: 'idle' | 'running' | 'success' | 'failed' | 'aborted' | 'error'
  instruction: string
  dry_run: boolean
  step_count: number
  motion_s: number
  max_motion_s: number
  elapsed_s: number
  summary: string
  error: string
  steps: AgentLoopStep[]
  plan?: AgentPlanStep[]
}

export interface AgentSessionRecord {
  id: string
  instruction: string
  model_name: string
  dry_run: number
  status: 'running' | 'success' | 'failed' | 'aborted' | 'error'
  summary: string
  total_steps: number
  started_at: string
  ended_at: string | null
}

export interface AgentSessionsResponse {
  ok: boolean
  sessions: AgentSessionRecord[]
}

export interface AgentSessionStepRow {
  step_index: number
  tool_name: string
  tool_args: string
  thought: string
  result: string
  tcp_x: number
  tcp_y: number
  tcp_z: number
  holding: number
  blocked: number
  latency_ms: number
  created_at: string
}

export interface AgentSessionDetailResponse {
  ok: boolean
  session: AgentSessionRecord
  steps: AgentSessionStepRow[]
}

export interface ManualCommandResponse {
  ok: boolean
  description: string
  action: string
  value_mm: number
  elapsed_s?: number
  holding?: boolean
  blocked?: boolean
  before: { x: number; y: number; z: number }
  after: { x: number; y: number; z: number }
  target_servos?: Record<string, number>
}

export interface CalibrationPointData {
  u: number | null
  v: number | null
  x_mm: number | null
  y_mm: number | null
  z_mm: number | null
  roll_deg?: number | null
  pitch_deg?: number | null
  mode?: 'teach' | 'servo'
}

export interface SagSampleData {
  slot: 'near' | 'far'
  x_mm: number
  y_mm: number
  z_mm: number
  radius_mm: number
  pitch_deg?: number
  mode?: 'teach' | 'servo'
}

export interface SagModelData {
  calibrated: boolean
  r0_mm: number
  c0_mm: number
  k_sag: number
  radius_span_mm?: number
  xy_offset_mm?: number[]
  samples?: Array<{
    slot: string
    x_mm: number
    y_mm: number
    z_mm: number
    radius_mm: number
    phys_z_mm: number
    sag_dz_mm: number
  }>
  posture_warning?: string
  j4_closed_loop_deg?: number
}

export interface Auto6DoFStatus {
  status: 'idle' | 'running' | 'solving' | 'done' | 'failed' | 'aborted'
  current_idx: number
  total_poses: number
  valid_views: number
  current_label: string
  last_corner_count: number
  preview_ts: number
  message: string
  error: string
  gate_reasons: string[]
  metrics: {
    intrinsic_rms_px?: number
    reproj_mean_px?: number
    reproj_rmse_px?: number
    reproj_p95_px?: number
    board_pos_std_mm?: number
    board_rot_std_deg?: number
  } | null
}

export interface CalibrationStateResponse {
  ok: boolean
  calibration: {
    version?: 'v1_homography' | 'v2_6dof'
    calibrated: boolean
    finalized?: boolean
    scan_ticks: Record<string, number> | null
    image_width: number
    image_height: number
    surface_z_mm: number | null
    table_plane?: number[] | null
    physical_table_plane?: number[] | null
    record_roll_deg?: number | null
    offset_dx_mm?: number
    offset_dy_mm?: number
    offset_dz_mm?: number
    points: Record<'P1' | 'P2' | 'P3' | 'P4' | 'P0', CalibrationPointData>
    homography: number[][] | null
    residual_field?: {
      kind: string
      sigma_mm: number
      max_correction_mm?: number
      centers_xy: number[][]
      weights_xy: number[][]
    } | null
    mean_error_mm: number | null
    check_error_mm: number | null
    diagnostics?: {
      quad_distortion_mm?: number | null
      near_v_norm?: number | null
      p0_delta_mm?: { dx_mm: number; dy_mm: number } | null
      warnings?: string[]
    } | null
    board_spec?: {
      cols: number
      rows: number
      square_mm: number
      marker_mm: number
      dict_name: string
      total_corners: number
      board_width_mm: number
      board_height_mm: number
    } | null
    camera_matrix?: number[][] | null
    dist_coeffs?: number[] | null
    cam_in_ee_tf?: number[][] | null
    board_plane_base?: number[] | null
    board_center_base_mm?: number[] | null
    depth_z_bias_mm?: number
    depth_consistency_mae_mm?: number | null
    metrics?: Auto6DoFStatus['metrics']
    sag_model?: SagModelData | null
    sag_samples?: { near: SagSampleData | null; far: SagSampleData | null } | null
    updated_at: string | null
  }
  has_snapshot: boolean
  snapshot_ts: number
  has_backup?: boolean
  has_home_pose?: boolean
  auto6dof?: Auto6DoFStatus
  charuco_board_spec?: {
    cols: number
    rows: number
    square_mm: number
    marker_mm: number
    dict_name: string
    total_corners: number
    board_width_mm: number
    board_height_mm: number
  }
  robot: {
    connected: boolean
    teach_mode: boolean
    ticks: Record<string, number>
    pose: TcpPose | null
  }
}

export interface EndEffectorTcpSample {
  ticks: Record<string, number>
  pitch_deg: number
  roll_deg: number
  x_mm: number
  y_mm: number
  z_mm: number
  error_mm?: number | null
}

export interface EndEffectorCalibrationData {
  calibrated: boolean
  finalized?: boolean
  gripper_calibrated: boolean
  tcp_calibrated: boolean
  open_tick: number
  close_tick: number
  hold_min_tick: number
  hold_max_tick: number
  relief_ticks: number
  tip_x_mm: number
  tip_y_mm: number
  tip_z_mm: number
  tcp_samples: Record<'T1' | 'T2' | 'T3' | 'T4', EndEffectorTcpSample | null>
  tcp_fit_error_mm: number | null
  updated_at: string | null
}

export interface EndEffectorStateResponse {
  ok: boolean
  calibration: EndEffectorCalibrationData
  defaults: EndEffectorCalibrationData
  robot: {
    connected: boolean
    teach_mode: boolean
    ticks: Record<string, number>
    pose: TcpPose | null
    gripper_tick: number | null
    gripper_pct: number | null
    gripper_load: number
    gripper_holding: boolean
  }
}

export interface DatasetEpisodeItem {
  episode_index: number
  length: number
  duration_s: number
  raw_duration_s: number
  session_id: string
  steps: number
  summary: string
  created_at: string
  video_url: string
  raw_video_url?: string
  has_raw_video?: boolean
}

export type DatasetSceneTag = '' | '工业' | '农业' | '家庭服务'

export interface DatasetSummary {
  slug: string
  name: string
  task: string
  scene_tag?: DatasetSceneTag
  fps: number
  target_episodes: number
  auto_return_scan: boolean
  total_episodes: number
  total_frames: number
  total_duration_s: number
  total_raw_duration_s: number
  created_at: string
  updated_at: string
  path: string
  codebase_version: string
  has_global_video?: boolean
  global_video_url?: string
}

export interface DatasetDetail extends DatasetSummary {
  episodes: DatasetEpisodeItem[]
}

export interface DatasetCollectorStatus {
  active: boolean
  slug: string | null
  session_id: string | null
  phase:
    | 'idle'
    | 'preparing_scan'
    | 'waiting_vlm'
    | 'recording_motion'
    | 'saving'
    | 'returning_scan'
    | 'committed'
    | 'discarded'
    | 'error'
  detail: string
  frame_count: number
  fps: number
  duration_s: number
  last_outcome: string
  last_reason: string
  last_episode: {
    episode_index: number
    length: number
    duration_s: number
    raw_duration_s?: number
    video_url: string
    raw_video_url?: string
  } | null
  replaying: boolean
  pending_saves?: number
  save_seq?: number
  last_save_error?: string
  replay_info: {
    slug: string
    episode_index: number
    status: string
    message: string
  } | null
}

export interface CameraLockInfo {
  enabled: boolean
  lock_awb: boolean
  lock_ae: boolean
  lock_af: boolean
}

export interface DatasetValidateReport {
  ok: boolean
  slug: string
  checked_episodes: number
  checked_frames: number
  issues: string[]
  warnings: string[]
  checked_at: string
}

export interface PolicyModelInfo {
  id: string
  user_id?: string
  uploaded_by?: string
  can_delete?: boolean
  type: string
  vision_backbone: string
  chunk_size: number
  n_action_steps: number
  camera_keys: string[]
  image_shape: number[] | null
  state_dim: number
  action_dim: number
  size_mb: number
  path: string
  readme: string
}

export interface PolicyRunnerStatus {
  running: boolean
  model_id: string | null
  phase: 'idle' | 'loading' | 'moving_scan' | 'running' | 'success' | 'stopped' | 'timeout' | 'error'
  detail: string
  chunk_count: number
  step_count: number
  fps: number
  last_infer_ms: number
  avg_infer_ms: number
  elapsed_s: number
  holding: boolean
  last_state: number[]
  last_action: number[]
  summary: string
  error: string
}
