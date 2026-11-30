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

export interface SimStatusResponse {
  available: boolean
  running_demo: boolean
  loop_demo: boolean
  phase: string
  wrist_roll_deg: number
  sim_time: number
  ticks: Record<string, number>
  joints_rad: number[]
  pose: TcpPose
  holding: boolean
  ball_in_cup: boolean
  ball_xyz: [number, number, number]
  cup_xyz: [number, number, number]
  xy_error_mm: number
  error?: string
}

export interface CalibrationPointData {
  u: number | null
  v: number | null
  x_mm: number | null
  y_mm: number | null
  z_mm: number | null
}

export interface CalibrationStateResponse {
  ok: boolean
  calibration: {
    calibrated: boolean
    scan_ticks: Record<string, number> | null
    image_width: number
    image_height: number
    surface_z_mm: number | null
    table_plane?: number[] | null
    offset_dx_mm?: number
    offset_dy_mm?: number
    offset_dz_mm?: number
    points: Record<'P1' | 'P2' | 'P3' | 'P4' | 'P0', CalibrationPointData>
    homography: number[][] | null
    mean_error_mm: number | null
    check_error_mm: number | null
    updated_at: string | null
  }
  has_snapshot: boolean
  snapshot_ts: number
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
}

export interface EndEffectorCalibrationData {
  calibrated: boolean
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
