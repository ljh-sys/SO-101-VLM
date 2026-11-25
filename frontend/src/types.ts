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

export interface HeightsConfigResponse {
  ok: boolean
  cruise_height_z: number
  grasp_height_z: number
  step_size_mm: number
  current_z?: number
  current_xyz?: { x: number; y: number; z: number }
}

export interface HeightsSaveRequest {
  cruise_height_z: number
  grasp_height_z: number
  step_size_mm: number
}

export interface HeightCaptureResponse {
  ok: boolean
  captured_target: 'cruise' | 'grasp'
  captured_z: number
  cruise_height_z: number
  grasp_height_z: number
  step_size_mm: number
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

export interface SocketMessage {
  type: string
  servos?: Record<string, ServoState>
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
  cruise_height_z?: number
  grasp_height_z?: number
  step_size_mm?: number
  at_cruise_height?: boolean
  gripper_open: boolean
}

export interface ManualCommandResponse {
  ok: boolean
  description: string
  action: string
  value_mm: number
  before: { x: number; y: number; z: number }
  after: { x: number; y: number; z: number }
  target_servos: Record<string, number>
}
