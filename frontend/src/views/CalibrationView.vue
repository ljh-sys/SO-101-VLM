<template>
  <AppHeader
    :has-sidebar="true"
    :connected="headerConnected"
    :status-text="headerStatusText"
  />
  <div class="mobile-drawer-backdrop" :class="{ 'is-open': mobileSidebarOpen }" @click="closeMobileSidebar" />

  <main class="calib-workspace">
    <aside class="calib-sidebar mobile-drawer-rail" :class="{ 'is-open': mobileSidebarOpen }">
      <div class="mobile-drawer-head">
        <span class="mobile-drawer-title">标定顺序</span>
        <button type="button" class="mobile-drawer-close" aria-label="收起侧边栏" @click="closeMobileSidebar">&times;</button>
      </div>
      <div class="rail-label">标定顺序</div>
      <button
        type="button"
        class="sidebar-nav-item"
        :class="{ active: activeTab === 'posture' }"
        @click="switchTab('posture')"
      >
        <span class="nav-item-main">
          <span class="nav-step-num" :class="postureLoaded && postureStatus.configured ? 'ok' : 'idle'">1</span>
          <span class="nav-item-title">姿态校准</span>
        </span>
        <span v-if="postureLoaded" class="status-text" :class="postureStatus.configured ? 'ok' : 'idle'">
          {{ postureStatus.configured ? '已配置' : '默认' }}
        </span>
      </button>

      <button
        type="button"
        class="sidebar-nav-item"
        :class="{ active: activeTab === 'end-effector' }"
        @click="switchTab('end-effector')"
      >
        <span class="nav-item-main">
          <span class="nav-step-num" :class="!eeLoaded ? 'idle' : (isEeStale ? 'warn' : (eeStatus.finalized ? 'ok' : (eeStatus.calibrated ? 'warn' : 'idle')))">2</span>
          <span class="nav-item-title">夹爪标定</span>
        </span>
        <span v-if="eeLoaded" class="status-text" :class="isEeStale ? 'warn' : (eeStatus.finalized ? 'ok' : (eeStatus.calibrated ? 'warn' : 'idle'))">
          {{ isEeStale ? '需重标' : (eeStatus.finalized ? '已完成' : (eeStatus.calibrated ? '进行中' : '未标定')) }}
        </span>
      </button>

      <button
        type="button"
        class="sidebar-nav-item"
        :class="{ active: activeTab === 'handeye' }"
        @click="switchTab('handeye')"
      >
        <span class="nav-item-main">
          <span class="nav-step-num" :class="!calibLoaded ? 'idle' : (isHandeyeStale ? 'warn' : (isHandeyeLocked ? 'ok' : (calib.calibrated ? 'warn' : 'idle')))">3</span>
          <span class="nav-item-title">手眼标定</span>
        </span>
        <span v-if="calibLoaded" class="status-text" :class="isHandeyeStale ? 'warn' : (isHandeyeLocked ? 'ok' : (calib.calibrated ? 'warn' : 'idle'))">
          {{ isHandeyeStale ? '需重标' : (isHandeyeLocked ? '已完成' : (calib.calibrated ? '待确认' : '未标定')) }}
        </span>
      </button>

      <!-- 侧栏底部收拢配置操作（无叠标题、顶栏不抖动） -->
      <div class="sidebar-footer">
        <div class="sidebar-io-row">
          <button
            type="button"
            class="sidebar-action-btn"
            :disabled="activeIoBusy === 'import'"
            @click="triggerCurrentImport"
          >
            <UploadOutlined />
            <span>导入</span>
          </button>
          <button
            type="button"
            class="sidebar-action-btn"
            :disabled="activeIoBusy === 'export'"
            @click="exportCurrent"
          >
            <DownloadOutlined />
            <span>导出</span>
          </button>
        </div>

        <a-popconfirm
          v-if="activeTab === 'posture'"
          title="确认将姿态校准恢复为出厂默认值？"
          ok-text="确认恢复"
          cancel-text="取消"
          ok-type="danger"
          placement="topLeft"
          @confirm="resetPosture"
        >
          <button type="button" class="sidebar-action-btn danger">
            <UndoOutlined />
            <span>恢复默认</span>
          </button>
        </a-popconfirm>

        <a-popconfirm
          v-else-if="activeTab === 'end-effector'"
          title="确认将夹爪标定恢复为出厂默认值？"
          ok-text="确认恢复"
          cancel-text="取消"
          ok-type="danger"
          placement="topLeft"
          @confirm="resetEndEffector"
        >
          <button type="button" class="sidebar-action-btn danger">
            <UndoOutlined />
            <span>恢复默认</span>
          </button>
        </a-popconfirm>

        <a-popconfirm
          v-else
          title="确认清空当前手眼标定并重新开始？"
          ok-text="确认清空"
          cancel-text="取消"
          ok-type="danger"
          placement="topLeft"
          @confirm="resetAll"
        >
          <button type="button" class="sidebar-action-btn danger" :disabled="busy === 'reset'">
            <DeleteOutlined />
            <span>清空标定</span>
          </button>
        </a-popconfirm>
      </div>
    </aside>

    <div class="calib-shell-content">
      <input
        ref="postureImportInput"
        type="file"
        accept=".json,application/json"
        class="hidden-file-input"
        @change="onPostureImportFileChange"
      >
      <input
        ref="handeyeImportInput"
        type="file"
        accept=".json,application/json"
        class="hidden-file-input"
        @change="onHandeyeImportFileChange"
      >
      <input
        ref="eeHeaderImportInput"
        type="file"
        accept=".json,application/json"
        class="hidden-file-input"
        @change="onEeHeaderImportFileChange"
      >
        <!-- 第 1 步：姿态校准（J1~J5 关节零位与方向） -->
        <PostureCalibPanel
          v-if="activeTab === 'posture'"
          ref="posturePanelRef"
          @status-change="onPostureStatusChange"
          @go-end-effector="switchToEndEffector"
        />

        <!-- 第 2 步：夹爪标定（单屏全开/空闭行程标定） -->
        <div v-else-if="activeTab === 'end-effector'" class="ee-tab-wrap">
          <EndEffectorCalibPanel
            ref="eePanelRef"
            @status-change="onEndEffectorStatusChange"
            @go-handeye="switchToHandeye"
          />
        </div>

        <!-- 第 3 步：手眼标定（默认 6-DoF ChArUco 一键自动标定，旧版 5 点按需展开） -->
        <div v-else class="calib-page">
          <div v-if="isHandeyeStale" class="order-alert warn">
            <span class="order-alert-text">
              {{ handeyeStaleMessage }}
            </span>
          </div>
          <div v-else-if="eeLoaded && !eeStatus.calibrated" class="order-alert">
            <span class="order-alert-text">
              建议先按顺序完成「1 姿态校准 → 2 夹爪标定」，再运行 18 秒一键手眼标定。
            </span>
            <a-button size="small" type="link" @click="switchTab('end-effector')">前往夹爪标定</a-button>
          </div>

          <!-- 默认主视图：极简 6-DoF ChArUco 全自动标定面板 -->
          <Handeye6DoFPanel
            v-if="!useLegacyHandeye"
            :calib="calib"
            :robot="robot"
            :camera-device="cameraDevice"
            :camera-resolution="cameraResolution"
            :camera-rotation="cameraRotation"
            :has-backup="hasCalibBackup"
            :has-home-pose="hasHomePose"
            :loaded="calibLoaded"
            :initial-auto6dof="auto6dofState"
            :active="pageActive && activeTab === 'handeye' && !useLegacyHandeye"
            @refresh="fetchState"
            @switch-legacy="useLegacyHandeye = true"
          />

          <!-- 高级回退：旧版 5 点手动单应标定（默认折叠隐藏） -->
          <template v-else>
            <div class="order-alert">
              <span class="order-alert-text">
                当前处于「旧版 5 点手动标定」兼容模式；推荐切回自动标定以支持换桌与倾斜桌面自适应。
              </span>
              <a-button size="small" type="primary" ghost @click="useLegacyHandeye = false">返回自动标定</a-button>
            </div>

          <a-card v-if="!isHandeyeLocked" :bordered="false" size="small" class="step-card">
            <a-steps
              :current="handeyeStep"
              size="small"
              class="clickable-steps"
              @change="onHandeyeStepChange"
            >
              <a-step title="扫描位与拍图" :status="handeyeStepStatus(0)" />
              <a-step title="图中选靶点" :status="handeyeStepStatus(1)" />
              <a-step title="录爪尖坐标" :status="handeyeStepStatus(2)" />
              <a-step title="飞往验收" :status="handeyeStepStatus(3)" />
            </a-steps>
          </a-card>

          <!-- 标定结束锁定只读视图（不可回看/点击流程） -->
          <div v-if="isHandeyeLocked" class="calib-layout">
            <section class="canvas-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">{{ showLive || !hasSnapshot ? '腕部实时画面' : '标定底图（只读）' }}</span>
                </template>
                <template v-if="hasSnapshot" #extra>
                  <a-radio-group
                    :value="showLive ? 'live' : 'snapshot'"
                    size="small"
                    @change="(e: any) => { showLive = e.target.value === 'live' }"
                  >
                    <a-radio-button value="live">实时</a-radio-button>
                    <a-radio-button value="snapshot">底图</a-radio-button>
                  </a-radio-group>
                </template>

                <div v-if="showLive || !hasSnapshot" class="stage-wrap">
                  <img
                    v-if="liveStreamUrl"
                    :src="liveStreamUrl"
                    alt="腕部相机实时画面"
                    class="stage-img"
                    @error="onLiveStreamError"
                  >
                  <div v-else class="stage-empty">未配置腕部相机</div>
                </div>
                <div
                  v-else
                  class="stage-wrap interactive"
                  @click="onCanvasClick"
                  @mousemove="onCanvasMouseMove"
                  @mouseleave="onCanvasMouseLeave"
                >
                  <img
                    ref="snapshotImgEl"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
                  <div
                    v-if="loupe.visible"
                    class="pixel-loupe"
                    :class="loupe.placeRight ? 'pos-right' : 'pos-left'"
                    :style="loupeStyle"
                  >
                    <span class="loupe-cross-h" />
                    <span class="loupe-cross-v" />
                    <span class="loupe-coord">{{ loupe.u.toFixed(1) }}, {{ loupe.v.toFixed(1) }}</span>
                  </div>
                  <svg
                    class="overlay-svg"
                    :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
                    preserveAspectRatio="xMidYMid meet"
                  >
                    <polygon
                      v-if="quadPolygonPoints"
                      :points="quadPolygonPoints"
                      fill="rgba(22, 119, 255, 0.06)"
                      stroke="#1677ff"
                      stroke-width="1.5"
                      stroke-dasharray="5 4"
                    />
                    <g v-for="pid in POINT_IDS" :key="pid">
                      <template v-if="calib.points[pid]?.u != null && calib.points[pid]?.v != null">
                        <circle
                          :cx="calib.points[pid].u!"
                          :cy="calib.points[pid].v!"
                          r="6"
                          fill="none"
                          :stroke="pid === 'P0' ? '#16a34a' : '#1677ff'"
                          stroke-width="1.8"
                        />
                        <text
                          :x="calib.points[pid].u! + 9"
                          :y="calib.points[pid].v! - 7"
                          :fill="pid === 'P0' ? '#16a34a' : '#1677ff'"
                          font-size="13"
                          font-weight="700"
                          stroke="#ffffff"
                          stroke-width="3"
                          paint-order="stroke"
                        >{{ pid }}</text>
                      </template>
                    </g>
                    <g v-if="verifyPin">
                      <circle :cx="verifyPin.u" :cy="verifyPin.v" r="9" fill="none" stroke="#9333ea" stroke-width="2.2" />
                      <circle :cx="verifyPin.u" :cy="verifyPin.v" r="2.5" fill="#9333ea" />
                      <text
                        :x="verifyPin.u + 12"
                        :y="verifyPin.v - 8"
                        fill="#9333ea"
                        font-size="13"
                        font-weight="700"
                        stroke="#ffffff"
                        stroke-width="3"
                        paint-order="stroke"
                      >({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</text>
                    </g>
                  </svg>
                </div>

                <div v-if="verifyPin && !showLive && hasSnapshot" class="verify-bar">
                  <span class="verify-coord">
                    预测坐标 <strong>({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</strong>
                  </span>
                  <a-space :size="8" wrap>
                    <a-select v-model:value="hoverMm" size="small" style="width: 118px">
                      <a-select-option :value="0">贴桌 +0mm</a-select-option>
                      <a-select-option :value="10">悬停 +10mm</a-select-option>
                      <a-select-option :value="15">悬停 +15mm</a-select-option>
                      <a-select-option :value="25">悬停 +25mm</a-select-option>
                      <a-select-option :value="40">悬停 +40mm</a-select-option>
                    </a-select>
                    <a-button
                      size="small"
                      type="primary"
                      :disabled="!robot.connected || robot.teach_mode"
                      :loading="busy === 'verify'"
                      @click="verifyGoto(verifyPin.u, verifyPin.v)"
                    >
                      <template #icon><SendOutlined /></template>
                      飞往验收
                    </a-button>
                  </a-space>
                </div>
              </a-card>
            </section>

            <aside class="control-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <div class="head-row">
                    <span class="card-title">手眼标定已完成</span>
                    <span class="done-badge">已生效</span>
                  </div>
                </template>
                <template v-if="calib.updated_at" #extra>
                  <span class="live-tcp">{{ calib.updated_at }}</span>
                </template>

                <div class="result-grid">
                  <div class="res-box">
                    <span class="res-k">桌面高度 Z</span>
                    <span class="res-v">{{ calib.surface_z_mm ?? '--' }} mm</span>
                  </div>
                  <div class="res-box">
                    <span class="res-k">标定精度</span>
                    <span class="res-v good">{{ calib.mean_error_mm != null ? `${calib.mean_error_mm} mm` : '--' }}</span>
                  </div>
                  <div class="res-box">
                    <span class="res-k">P0 检验</span>
                    <span class="res-v" :class="{ good: (calib.check_error_mm ?? 99) < 3.5 }">
                      {{ calib.check_error_mm != null ? `${calib.check_error_mm} mm` : '未录 P0' }}
                    </span>
                  </div>
                </div>

                <div v-if="calib.diagnostics?.warnings?.length" class="diag-warn-box">
                  <div v-for="(w, wi) in calib.diagnostics.warnings" :key="wi" class="diag-warn-item">
                    {{ w }}
                  </div>
                </div>

                <div class="btn-row verify-actions">
                  <a-select v-model:value="hoverMm" size="small" style="width: 112px">
                    <a-select-option :value="0">贴桌 +0mm</a-select-option>
                    <a-select-option :value="10">悬停 +10mm</a-select-option>
                    <a-select-option :value="15">悬停 +15mm</a-select-option>
                    <a-select-option :value="25">悬停 +25mm</a-select-option>
                    <a-select-option :value="40">悬停 +40mm</a-select-option>
                  </a-select>
                  <a-button
                    type="primary"
                    size="small"
                    :disabled="!calib.calibrated || !robot.connected || robot.teach_mode"
                    :loading="busy === 'verify'"
                    @click="verifyP0"
                  >
                    <template #icon><SendOutlined /></template>
                    飞往 P0 验收
                  </a-button>
                  <a-button
                    size="small"
                    :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
                    :loading="busy === 'goto_scan'"
                    @click="gotoScanPose"
                  >
                    回到扫描位
                  </a-button>
                </div>

                <div class="locked-note">
                  标定已锁定生效，可随时点击「飞往 P0 验收」或切到「底图」点选任意点验证精度；如需重标请点击左下角「清空标定」。
                </div>
              </a-card>
            </aside>
          </div>

          <!-- 第 1 步：扫描位与拍图 -->
          <div v-else-if="handeyeStep === 0" class="calib-layout">
            <section class="canvas-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">{{ showLive ? '腕部实时画面' : '已拍摄标定图' }}</span>
                </template>
                <template #extra>
                  <a-radio-group
                    :value="showLive ? 'live' : 'snapshot'"
                    size="small"
                    @change="(e: any) => { if (e.target.value === 'live' || hasSnapshot) showLive = e.target.value === 'live' }"
                  >
                    <a-radio-button value="live">实时</a-radio-button>
                    <a-radio-button value="snapshot" :disabled="!hasSnapshot">标定图</a-radio-button>
                  </a-radio-group>
                </template>

                <div v-if="showLive" class="stage-wrap">
                  <img
                    v-if="liveStreamUrl"
                    :src="liveStreamUrl"
                    alt="腕部相机实时画面"
                    class="stage-img"
                    @error="onLiveStreamError"
                  >
                  <div v-else class="stage-empty">
                    未配置腕部相机，请先前往 <RouterLink to="/settings?tab=camera">设置 → 腕部相机</RouterLink> 选择设备
                  </div>
                </div>
                <div v-else class="stage-wrap">
                  <img :src="snapshotUrl" alt="手眼标定图" class="stage-img" draggable="false">
                </div>
              </a-card>
            </section>

            <aside class="control-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">扫描位与拍图</span>
                </template>

                <div class="step-actions-vertical">
                  <div class="action-item">
                    <div class="action-meta">
                      <strong>① 确定扫描位</strong>
                      <span class="live-tcp">{{ calib.scan_ticks ? '已保存' : '摆好俯拍视野后保存' }}</span>
                    </div>
                    <a-space :size="6">
                      <a-button
                        size="small"
                        type="primary"
                        :disabled="!robot.connected"
                        :loading="busy === 'save_scan'"
                        @click="saveScanPose"
                      >
                        <template #icon><SaveOutlined /></template>
                        保存
                      </a-button>
                      <a-button
                        size="small"
                        :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
                        :loading="busy === 'goto_scan'"
                        @click="gotoScanPose"
                      >
                        <template #icon><AimOutlined /></template>
                        归位
                      </a-button>
                    </a-space>
                  </div>

                  <div class="action-item">
                    <div class="action-meta">
                      <strong>② 拍摄标定图</strong>
                      <span class="live-tcp">{{ hasSnapshot ? `${calib.image_width}×${calib.image_height} px` : '标定板尽量近处偏左覆盖常用抓取区，4 角完整入镜' }}</span>
                    </div>
                    <a-button
                      size="small"
                      type="primary"
                      :loading="busy === 'capture'"
                      @click="captureSnapshot"
                    >
                      <template #icon><CameraOutlined /></template>
                      拍图
                    </a-button>
                  </div>
                </div>

                <div class="wizard-footer end">
                  <a-button
                    type="primary"
                    :disabled="!hasSnapshot"
                    @click="goHandeyeStep(1)"
                  >
                    下一步
                  </a-button>
                </div>
              </a-card>
            </aside>
          </div>

          <!-- 第 2 步：图中选靶点（仅操作像素点） -->
          <div v-else-if="handeyeStep === 1" class="calib-layout">
            <section class="canvas-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <div class="head-row">
                    <span class="card-title">标定画布</span>
                    <span v-if="pickingPoint" class="pick-banner">
                      点击图中 <strong>{{ pickingPoint }}</strong> 十字中心
                    </span>
                  </div>
                </template>

                <div
                  class="stage-wrap interactive"
                  @click="onCanvasClick"
                  @mousemove="onCanvasMouseMove"
                  @mouseleave="onCanvasMouseLeave"
                >
                  <img
                    ref="snapshotImgEl"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
                  <div
                    v-if="loupe.visible"
                    class="pixel-loupe"
                    :class="loupe.placeRight ? 'pos-right' : 'pos-left'"
                    :style="loupeStyle"
                  >
                    <span class="loupe-cross-h" />
                    <span class="loupe-cross-v" />
                    <span class="loupe-coord">{{ loupe.u.toFixed(1) }}, {{ loupe.v.toFixed(1) }}</span>
                  </div>
                  <svg
                    class="overlay-svg"
                    :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
                    preserveAspectRatio="xMidYMid meet"
                  >
                    <polygon
                      v-if="quadPolygonPoints"
                      :points="quadPolygonPoints"
                      fill="rgba(22, 119, 255, 0.08)"
                      stroke="#1677ff"
                      stroke-width="1.5"
                      stroke-dasharray="5 4"
                    />
                    <g v-for="pid in POINT_IDS" :key="pid">
                      <template v-if="calib.points[pid]?.u != null && calib.points[pid]?.v != null">
                        <circle
                          :cx="calib.points[pid].u!"
                          :cy="calib.points[pid].v!"
                          :r="pid === pickingPoint ? 10 : 7"
                          fill="none"
                          :stroke="pointColor(pid)"
                          stroke-width="2"
                        />
                        <line
                          :x1="calib.points[pid].u! - 12"
                          :y1="calib.points[pid].v!"
                          :x2="calib.points[pid].u! + 12"
                          :y2="calib.points[pid].v!"
                          :stroke="pointColor(pid)"
                          stroke-width="1.5"
                        />
                        <line
                          :x1="calib.points[pid].u!"
                          :y1="calib.points[pid].v! - 12"
                          :x2="calib.points[pid].u!"
                          :y2="calib.points[pid].v! + 12"
                          :stroke="pointColor(pid)"
                          stroke-width="1.5"
                        />
                        <text
                          :x="calib.points[pid].u! + 10"
                          :y="calib.points[pid].v! - 8"
                          :fill="pointColor(pid)"
                          font-size="14"
                          font-weight="700"
                          stroke="#ffffff"
                          stroke-width="3"
                          paint-order="stroke"
                        >{{ pid }}</text>
                      </template>
                    </g>
                  </svg>
                </div>
              </a-card>
            </section>

            <aside class="control-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">靶点像素</span>
                </template>

                <div class="point-list">
                  <div
                    v-for="pid in POINT_IDS"
                    :key="pid"
                    class="point-row"
                    :class="{ picking: pickingPoint === pid }"
                    @click="pickingPoint = pid"
                  >
                    <div class="pt-id">
                      <span class="pt-dot" :style="{ background: pointColor(pid) }" />
                      <strong>{{ pid }}</strong>
                      <span class="pt-hint">{{ POINT_HINTS[pid] }}</span>
                    </div>
                    <div class="pt-vals">
                      <span class="pt-val" :class="{ ok: calib.points[pid]?.u != null }">
                        {{ calib.points[pid]?.u != null ? `${Math.round(calib.points[pid].u!)}, ${Math.round(calib.points[pid].v!)} px` : '待点图' }}
                      </span>
                    </div>
                    <a-button
                      size="small"
                      :type="pickingPoint === pid ? 'primary' : 'default'"
                      @click.stop="pickingPoint = pid"
                    >
                      <template #icon><AimOutlined /></template>
                      点图
                    </a-button>
                  </div>
                </div>

                <div class="wizard-footer">
                  <a-button @click="goHandeyeStep(0)">上一步</a-button>
                  <a-button
                    type="primary"
                    :disabled="!allFourPixelsReady"
                    @click="goHandeyeStep(2)"
                  >
                    下一步：录爪尖坐标
                  </a-button>
                </div>
              </a-card>
            </aside>
          </div>

          <!-- 第 3 步：录机械臂爪尖坐标并解算 -->
          <div v-else-if="handeyeStep === 2" class="calib-layout">
            <section class="canvas-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">靶点位置参考图</span>
                </template>

                <div class="stage-wrap">
                  <img
                    v-if="hasSnapshot"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
                  <img
                    v-else-if="liveStreamUrl"
                    :src="liveStreamUrl"
                    alt="腕部相机实时画面"
                    class="stage-img"
                  >
                  <svg
                    v-if="hasSnapshot"
                    class="overlay-svg"
                    :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
                    preserveAspectRatio="xMidYMid meet"
                  >
                    <polygon
                      v-if="quadPolygonPoints"
                      :points="quadPolygonPoints"
                      fill="rgba(22, 119, 255, 0.08)"
                      stroke="#1677ff"
                      stroke-width="1.5"
                      stroke-dasharray="5 4"
                    />
                    <g v-for="pid in POINT_IDS" :key="pid">
                      <template v-if="calib.points[pid]?.u != null && calib.points[pid]?.v != null">
                        <circle
                          :cx="calib.points[pid].u!"
                          :cy="calib.points[pid].v!"
                          r="8"
                          fill="none"
                          :stroke="calib.points[pid]?.x_mm != null ? '#16a34a' : '#1677ff'"
                          stroke-width="2"
                        />
                        <text
                          :x="calib.points[pid].u! + 10"
                          :y="calib.points[pid].v! - 8"
                          :fill="calib.points[pid]?.x_mm != null ? '#16a34a' : '#1677ff'"
                          font-size="14"
                          font-weight="700"
                          stroke="#ffffff"
                          stroke-width="3"
                          paint-order="stroke"
                        >{{ pid }}</text>
                      </template>
                    </g>
                  </svg>
                </div>
              </a-card>
            </section>

            <aside class="control-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <div class="head-row">
                    <span class="card-title">录入爪尖坐标</span>
                    <span v-if="robot.pose" class="live-tcp">
                      ({{ robot.pose.x_mm }}, {{ robot.pose.y_mm }}, {{ robot.pose.z_mm }}) mm
                    </span>
                  </div>
                </template>

                <div class="step-guide-tip">
                  推荐先用示教模式粗录或直接<strong>关闭示教（通电态）</strong>，用下方微调键把完全闭合的爪尖在贴近纸面（0~2mm）处对准十字中心录入，可把 D405 重力形变与舵机静差一并吸收。
                </div>

                <div class="point-list">
                  <div
                    v-for="pid in POINT_IDS"
                    :key="pid"
                    class="point-row"
                    :class="{ recorded: calib.points[pid]?.x_mm != null }"
                  >
                    <div class="pt-id">
                      <span
                        class="pt-dot"
                        :style="{ background: calib.points[pid]?.x_mm != null ? '#16a34a' : '#94a3b8' }"
                      />
                      <strong>{{ pid }}</strong>
                      <span class="pt-hint">{{ POINT_HINTS[pid] }}</span>
                      <span
                        v-if="calib.points[pid]?.mode"
                        class="pt-mode-tag"
                        :class="calib.points[pid]?.mode"
                      >
                        {{ calib.points[pid]?.mode === 'servo' ? '通电' : '示教' }}
                      </span>
                    </div>
                    <div class="pt-vals">
                      <span class="pt-val" :class="{ ok: calib.points[pid]?.x_mm != null }">
                        {{
                          calib.points[pid]?.x_mm != null
                            ? `${calib.points[pid].x_mm}, ${calib.points[pid].y_mm}, ${calib.points[pid].z_mm} mm`
                            : '待录爪尖'
                        }}
                      </span>
                    </div>
                    <div class="pt-actions">
                      <a-button
                        v-if="calib.calibrated && calib.points[pid]?.u != null && calib.points[pid]?.v != null"
                        size="small"
                        :disabled="!robot.connected || robot.teach_mode"
                        :loading="busy === `fly_${pid}`"
                        title="通电飞到该点上方 +5mm，再用下方点动键微调对准"
                        @click="flyToPointForRefine(pid)"
                      >
                        飞往
                      </a-button>
                      <a-button
                        size="small"
                        type="primary"
                        :disabled="!robot.connected"
                        :loading="busy === `robot_${pid}`"
                        @click="recordRobotPoint(pid)"
                      >
                        <template #icon><PushpinOutlined /></template>
                        录入
                      </a-button>
                    </div>
                  </div>
                </div>

                <!-- 通电伺服毫米级微调面板（同态标定） -->
                <div class="servo-jog-box">
                  <div class="servo-jog-head">
                    <span class="servo-jog-title">通电伺服微调</span>
                    <div class="servo-jog-opts">
                      <div class="step-pills">
                        <button
                          v-for="s in [1, 5, 15]"
                          :key="s"
                          type="button"
                          class="step-pill"
                          :class="{ active: jogStepMm === s }"
                          @click="jogStepMm = s"
                        >
                          {{ s }}mm
                        </button>
                      </div>
                      <a-select
                        v-model:value="recordHoverOffset"
                        size="small"
                        style="width: 96px"
                        title="通电悬停对准纸面时设置该悬空余量，录入时自动从 Z 轴扣减"
                      >
                        <a-select-option :value="0">贴桌 0mm</a-select-option>
                        <a-select-option :value="2">悬空 2mm</a-select-option>
                        <a-select-option :value="5">悬空 5mm</a-select-option>
                      </a-select>
                    </div>
                  </div>
                  <div v-if="robot.teach_mode" class="servo-jog-hint">
                    当前为卸力示教模式；关闭顶部「示教模式」后可用下方按键通电点动精调。
                  </div>
                  <div class="servo-jog-grid">
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(jogStepMm, 0, 0)">前 +X</a-button>
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(-jogStepMm, 0, 0)">后 -X</a-button>
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(0, jogStepMm, 0)">左 +Y</a-button>
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(0, -jogStepMm, 0)">右 -Y</a-button>
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(0, 0, jogStepMm)">上 +Z</a-button>
                    <a-button size="small" :disabled="!robot.connected || robot.teach_mode || busy === 'jog'" @click="jogCalib(0, 0, -jogStepMm)">下 -Z</a-button>
                  </div>
                </div>

                <div class="wizard-footer">
                  <a-button @click="goHandeyeStep(1)">上一步</a-button>
                  <a-button
                    type="primary"
                    :disabled="!canSolve"
                    :loading="busy === 'solve'"
                    @click="solveAndAdvance"
                  >
                    解算并进入验收
                  </a-button>
                </div>
              </a-card>
            </aside>
          </div>

          <!-- 第 4 步：飞往验收与残差清零 -->
          <div v-else class="calib-layout">
            <section class="canvas-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <div class="head-row">
                    <span class="card-title">验收画布</span>
                    <span class="live-tcp">点击图中任意处预测并飞往验收</span>
                  </div>
                </template>
                <template #extra>
                  <a-radio-group
                    :value="showLive ? 'live' : 'snapshot'"
                    size="small"
                    @change="(e: any) => { if (e.target.value === 'live' || hasSnapshot) showLive = e.target.value === 'live' }"
                  >
                    <a-radio-button value="snapshot" :disabled="!hasSnapshot">验收图</a-radio-button>
                    <a-radio-button value="live">实时</a-radio-button>
                  </a-radio-group>
                </template>

                <div v-if="showLive || !hasSnapshot" class="stage-wrap">
                  <img
                    v-if="liveStreamUrl"
                    :src="liveStreamUrl"
                    alt="腕部相机实时画面"
                    class="stage-img"
                    @error="onLiveStreamError"
                  >
                  <div v-else class="stage-empty">未配置腕部相机</div>
                </div>
                <div
                  v-else
                  class="stage-wrap interactive"
                  @click="onCanvasClick"
                  @mousemove="onCanvasMouseMove"
                  @mouseleave="onCanvasMouseLeave"
                >
                  <img
                    ref="snapshotImgEl"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
                  <div
                    v-if="loupe.visible"
                    class="pixel-loupe"
                    :class="loupe.placeRight ? 'pos-right' : 'pos-left'"
                    :style="loupeStyle"
                  >
                    <span class="loupe-cross-h" />
                    <span class="loupe-cross-v" />
                    <span class="loupe-coord">{{ loupe.u.toFixed(1) }}, {{ loupe.v.toFixed(1) }}</span>
                  </div>
                  <svg
                    class="overlay-svg"
                    :viewBox="`0 0 ${calib.image_width || 640} ${calib.image_height || 480}`"
                    preserveAspectRatio="xMidYMid meet"
                  >
                    <polygon
                      v-if="quadPolygonPoints"
                      :points="quadPolygonPoints"
                      fill="rgba(22, 119, 255, 0.06)"
                      stroke="#1677ff"
                      stroke-width="1.5"
                      stroke-dasharray="5 4"
                    />
                    <g v-for="pid in POINT_IDS" :key="pid">
                      <template v-if="calib.points[pid]?.u != null && calib.points[pid]?.v != null">
                        <circle
                          :cx="calib.points[pid].u!"
                          :cy="calib.points[pid].v!"
                          r="6"
                          fill="none"
                          :stroke="pid === 'P0' ? '#16a34a' : '#1677ff'"
                          stroke-width="1.8"
                        />
                        <text
                          :x="calib.points[pid].u! + 9"
                          :y="calib.points[pid].v! - 7"
                          :fill="pid === 'P0' ? '#16a34a' : '#1677ff'"
                          font-size="13"
                          font-weight="700"
                          stroke="#ffffff"
                          stroke-width="3"
                          paint-order="stroke"
                        >{{ pid }}</text>
                      </template>
                    </g>
                    <g v-if="verifyPin">
                      <circle :cx="verifyPin.u" :cy="verifyPin.v" r="9" fill="none" stroke="#9333ea" stroke-width="2.2" />
                      <circle :cx="verifyPin.u" :cy="verifyPin.v" r="2.5" fill="#9333ea" />
                      <text
                        :x="verifyPin.u + 12"
                        :y="verifyPin.v - 8"
                        fill="#9333ea"
                        font-size="13"
                        font-weight="700"
                        stroke="#ffffff"
                        stroke-width="3"
                        paint-order="stroke"
                      >({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</text>
                    </g>
                  </svg>
                </div>

                <div v-if="verifyPin && !showLive && hasSnapshot" class="verify-bar">
                  <span class="verify-coord">
                    预测坐标 <strong>({{ verifyPin.x_mm }}, {{ verifyPin.y_mm }}) mm</strong>
                  </span>
                  <a-space :size="8" wrap>
                    <a-select v-model:value="hoverMm" size="small" style="width: 118px">
                      <a-select-option :value="0">贴桌 +0mm</a-select-option>
                      <a-select-option :value="10">悬停 +10mm</a-select-option>
                      <a-select-option :value="15">悬停 +15mm</a-select-option>
                      <a-select-option :value="25">悬停 +25mm</a-select-option>
                      <a-select-option :value="40">悬停 +40mm</a-select-option>
                    </a-select>
                    <a-button
                      size="small"
                      type="primary"
                      :disabled="!robot.connected || robot.teach_mode"
                      :loading="busy === 'verify'"
                      @click="verifyGoto(verifyPin.u, verifyPin.v)"
                    >
                      <template #icon><SendOutlined /></template>
                      飞往
                    </a-button>
                    <a-button
                      size="small"
                      :disabled="!robot.connected"
                      :loading="busy === 'refine'"
                      @click="refineOffset(verifyPin.u, verifyPin.v)"
                    >
                      <template #icon><CompassOutlined /></template>
                      清残差
                    </a-button>
                  </a-space>
                </div>
              </a-card>
            </section>

            <aside class="control-col">
              <a-card :bordered="false" size="small" class="panel-card">
                <template #title>
                  <span class="card-title">精度验收与残差清零</span>
                </template>

                <div class="result-grid">
                  <div class="res-box">
                    <span class="res-k">桌面高度 Z</span>
                    <span class="res-v">{{ calib.surface_z_mm ?? '--' }} mm</span>
                  </div>
                  <div class="res-box">
                    <span class="res-k">拟合误差{{ calib.residual_field ? ' · RBF' : '' }}</span>
                    <span class="res-v good">{{ calib.mean_error_mm ?? '--' }} mm</span>
                  </div>
                  <div class="res-box">
                    <span class="res-k">P0 检验</span>
                    <span class="res-v" :class="{ good: (calib.check_error_mm ?? 99) < 3.5 }">
                      {{ calib.check_error_mm != null ? `${calib.check_error_mm} mm` : '未录 P0' }}
                    </span>
                  </div>
                </div>

                <div v-if="calib.diagnostics?.warnings?.length" class="diag-warn-box">
                  <div v-for="(w, wi) in calib.diagnostics.warnings" :key="wi" class="diag-warn-item">
                    {{ w }}
                  </div>
                </div>

                <div v-if="hasOffsetCorrection" class="offset-summary">
                  已补偿残差：ΔX={{ calib.offset_dx_mm }} · ΔY={{ calib.offset_dy_mm }} · ΔZ={{ calib.offset_dz_mm }} mm
                </div>

                <div class="btn-row verify-actions">
                  <a-button
                    type="primary"
                    :disabled="!calib.calibrated || !robot.connected || robot.teach_mode"
                    :loading="busy === 'verify'"
                    @click="verifyP0"
                  >
                    飞往 P0 验收
                  </a-button>
                  <a-button
                    :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
                    :loading="busy === 'goto_scan'"
                    @click="gotoScanPose"
                  >
                    回到扫描位
                  </a-button>
                </div>

                <div class="wizard-footer">
                  <a-space :size="8">
                    <a-button @click="goHandeyeStep(2)">上一步：修改采点</a-button>
                    <a-button @click="goHandeyeStep(0)">重新拍图</a-button>
                  </a-space>
                  <a-button
                    type="primary"
                    :loading="busy === 'finalize'"
                    @click="finalizeHandeye"
                  >
                    完成并锁定标定
                  </a-button>
                </div>
              </a-card>
            </aside>
          </div>
          </template>
        </div>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onActivated, onDeactivated, onMounted, reactive, ref, watch } from 'vue'
import { useRoute, useRouter } from 'vue-router'
import {
  App as AntApp,
  Button as AButton,
  Card as ACard,
  Popconfirm as APopconfirm,
  RadioButton as ARadioButton,
  RadioGroup as ARadioGroup,
  Select as ASelect,
  SelectOption as ASelectOption,
  Space as ASpace,
  Step as AStep,
  Steps as ASteps,
} from 'ant-design-vue'
import {
  AimOutlined,
  CameraOutlined,
  CompassOutlined,
  DeleteOutlined,
  DownloadOutlined,
  PushpinOutlined,
  SaveOutlined,
  SendOutlined,
  UndoOutlined,
  UploadOutlined,
} from '@ant-design/icons-vue'
import AppHeader from '../components/AppHeader.vue'
import EndEffectorCalibPanel from '../components/EndEffectorCalibPanel.vue'
import PostureCalibPanel from '../components/PostureCalibPanel.vue'
import Handeye6DoFPanel from '../components/Handeye6DoFPanel.vue'
import { useTeachMode } from '../composables/useTeachMode'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import { useSmartPoll } from '../composables/useSmartPoll'
import { api, errorMessage } from '../api'
import type { Auto6DoFStatus, CalibrationStateResponse, EndEffectorStateResponse, SettingsResponse } from '../types'

type CalibTab = 'posture' | 'end-effector' | 'handeye'
type PointId = 'P1' | 'P2' | 'P3' | 'P4' | 'P0'

const POINT_IDS: PointId[] = ['P1', 'P2', 'P3', 'P4', 'P0']
const POINT_HINTS: Record<PointId, string> = {
  P1: '近左',
  P2: '近右',
  P3: '远左',
  P4: '远右',
  P0: '验收',
}

const route = useRoute()
const router = useRouter()
const { message, modal } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()
const { mobileSidebarOpen, closeMobileSidebar } = useMobileSidebar()

function resolveTab(raw: unknown): CalibTab {
  if (raw === 'handeye' || raw === 'end-effector' || raw === 'posture') return raw
  return 'posture'
}

const activeTab = ref<CalibTab>(resolveTab(route.query.tab))
const posturePanelRef = ref<InstanceType<typeof PostureCalibPanel> | null>(null)
const eePanelRef = ref<InstanceType<typeof EndEffectorCalibPanel> | null>(null)
const postureLoaded = ref(false)
const eeLoaded = ref(false)
const calibLoaded = ref(false)
const postureImportInput = ref<HTMLInputElement | null>(null)
const handeyeImportInput = ref<HTMLInputElement | null>(null)
const eeHeaderImportInput = ref<HTMLInputElement | null>(null)
const eeBusy = ref<string | null>(null)
const postureStatus = reactive({
  connected: false,
  configured: false,
  updated_at: null as string | null,
})
const eeStatus = reactive({
  connected: false,
  calibrated: false,
  finalized: false,
  updated_at: null as string | null,
})

const handeyeStep = ref(0)
const useLegacyHandeye = ref(false)
const hasCalibBackup = ref(false)
const hasHomePose = ref(true)
const auto6dofState = ref<Auto6DoFStatus | undefined>(undefined)
const showLive = ref(true)
const pickingPoint = ref<PointId | null>('P1')
const hasSnapshot = ref(false)
const snapshotTs = ref(0)
const hoverMm = ref(15)
const busy = ref<string | null>(null)
const cameraDevice = ref('')
const cameraResolution = ref('640x480')
const cameraRotation = ref(0)
const snapshotImgEl = ref<HTMLImageElement | null>(null)
const verifyPin = ref<{ u: number; v: number; x_mm: number; y_mm: number } | null>(null)
const pageActive = ref(true)
const jogStepMm = ref(5)
const recordHoverOffset = ref(0)

const LOUPE_SIZE = 120
const LOUPE_ZOOM = 4
const loupe = reactive({
  visible: false,
  u: 0,
  v: 0,
  placeRight: true,
})

const loupeStyle = computed(() => {
  const natW = calib.image_width || 640
  const natH = calib.image_height || 480
  return {
    backgroundImage: `url("${snapshotUrl.value}")`,
    backgroundSize: `${natW * LOUPE_ZOOM}px ${natH * LOUPE_ZOOM}px`,
    backgroundPosition: `${LOUPE_SIZE / 2 - loupe.u * LOUPE_ZOOM}px ${LOUPE_SIZE / 2 - loupe.v * LOUPE_ZOOM}px`,
  }
})

const calib = reactive<CalibrationStateResponse['calibration']>({
  calibrated: false,
  finalized: false,
  scan_ticks: null,
  image_width: 640,
  image_height: 480,
  surface_z_mm: null,
  table_plane: null,
  offset_dx_mm: 0,
  offset_dy_mm: 0,
  offset_dz_mm: 0,
  points: {
    P1: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P2: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P3: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P4: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
    P0: { u: null, v: null, x_mm: null, y_mm: null, z_mm: null },
  },
  homography: null,
  residual_field: null,
  mean_error_mm: null,
  check_error_mm: null,
  updated_at: null,
})

const robot = reactive<CalibrationStateResponse['robot']>({
  connected: false,
  teach_mode: false,
  ticks: {},
  pose: null,
})

const headerConnected = computed(() => {
  if (activeTab.value === 'posture') return postureStatus.connected || robot.connected
  if (activeTab.value === 'end-effector') return eeStatus.connected
  return robot.connected
})

const headerStatusText = computed(() => {
  if (activeTab.value === 'posture') {
    if (postureStatus.configured) return '已配置姿态校准'
    return headerConnected.value ? '串口已连接' : '未连接'
  }
  if (activeTab.value === 'end-effector') {
    if (eeStatus.calibrated) return '已完成夹爪标定'
    return eeStatus.connected ? '串口已连接' : '未连接'
  }
  if (calib.calibrated) return '已完成手眼标定'
  return robot.connected ? '串口已连接' : '未连接'
})

const activeIoBusy = computed(() => {
  if (activeTab.value === 'handeye') return busy.value
  if (activeTab.value === 'end-effector') return eeBusy.value
  return null
})

const liveStreamNonce = ref(Date.now())
let liveRetryTimer: ReturnType<typeof setTimeout> | null = null

function refreshLiveStream(): void {
  liveStreamNonce.value = Date.now()
}

function onLiveStreamError(): void {
  if (!pageActive.value || activeTab.value !== 'handeye' || !showLive.value) return
  if (liveRetryTimer) return
  liveRetryTimer = setTimeout(() => {
    liveRetryTimer = null
    if (pageActive.value && activeTab.value === 'handeye' && showLive.value) {
      liveStreamNonce.value = Date.now()
    }
  }, 800)
}

const liveStreamUrl = computed(() => {
  if (!pageActive.value || activeTab.value !== 'handeye' || !useLegacyHandeye.value || !cameraDevice.value) return ''
  const [w, h] = cameraResolution.value.split('x').map(Number)
  const isRemote = !['localhost', '127.0.0.1', '::1'].includes(location.hostname)
    && !/^(10\.|192\.168\.|172\.(1[6-9]|2\d|3[01])\.)/.test(location.hostname)
  const maxFps = isRemote ? 15 : 30
  return `/api/camera/stream?device=${encodeURIComponent(cameraDevice.value)}&width=${w || 640}&height=${h || 480}&fps=30&max_fps=${maxFps}&rotate=${cameraRotation.value}&t=${liveStreamNonce.value}`
})

watch([showLive, activeTab, pageActive], ([live, tab, active]) => {
  if (live && tab === 'handeye' && active) {
    refreshLiveStream()
  }
})

const snapshotUrl = computed(() => `/api/calibration/snapshot?t=${snapshotTs.value}`)

const allFourPixelsReady = computed(() =>
  (['P1', 'P2', 'P3', 'P4'] as const).every((pid) => {
    const pt = calib.points[pid]
    return pt && pt.u != null && pt.v != null
  }),
)

const allFourRobotsReady = computed(() =>
  (['P1', 'P2', 'P3', 'P4'] as const).every((pid) => {
    const pt = calib.points[pid]
    return pt && pt.x_mm != null && pt.y_mm != null && pt.z_mm != null
  }),
)

const canSolve = computed(() => allFourPixelsReady.value && allFourRobotsReady.value)

const hasOffsetCorrection = computed(() =>
  Boolean(
    calib.calibrated
    && ((calib.offset_dx_mm ?? 0) !== 0 || (calib.offset_dy_mm ?? 0) !== 0 || (calib.offset_dz_mm ?? 0) !== 0),
  ),
)

const recordedPointsCount = computed(() =>
  POINT_IDS.filter((pid) => {
    const pt = calib.points[pid]
    return pt && (pt.u != null || pt.x_mm != null)
  }).length,
)

const isHandeyeLocked = computed(() => Boolean(calib.finalized && calib.calibrated))

function parseCalibStamp(ts: string | null | undefined): number | null {
  if (!ts) return null
  const normalized = ts.includes('T') ? ts : ts.replace(' ', 'T')
  const ms = Date.parse(normalized)
  return Number.isFinite(ms) ? ms : null
}

// 姿态校准修改后由后端自动联动同步末端 TCP 与手眼参数，不再将末端/手眼标为「需重标」
const isEeStale = computed(() => false)

const isHandeyeStale = computed(() => {
  if (!calib.calibrated || calib.version === 'v2_6dof') return false
  const heMs = parseCalibStamp(calib.updated_at)
  if (heMs === null) return false
  const eeMs = eeStatus.calibrated ? parseCalibStamp(eeStatus.updated_at) : null
  return eeMs !== null && eeMs > heMs + 5000
})

const handeyeStaleMessage = computed(() => {
  const heMs = parseCalibStamp(calib.updated_at)
  const eeMs = eeStatus.calibrated ? parseCalibStamp(eeStatus.updated_at) : null
  if (heMs !== null && eeMs !== null && eeMs > heMs + 5000) {
    return `检测到「末端标定」更新时间（${eeStatus.updated_at}）晚于「手眼标定」（${calib.updated_at}），当前手眼参数基于旧指尖 TCP，建议清空后重新标定手眼。`
  }
  return ''
})

const hasExistingHandeyeData = computed(() =>
  Boolean(
    calib.calibrated
    || calib.finalized
    || calib.scan_ticks
    || recordedPointsCount.value > 0
    || calib.homography,
  ),
)

const quadPolygonPoints = computed(() => {
  const order: PointId[] = ['P1', 'P2', 'P4', 'P3']
  const pts = order.map((pid) => calib.points[pid])
  if (pts.some((p) => !p || p.u == null || p.v == null)) return ''
  return pts.map((p) => `${p!.u},${p!.v}`).join(' ')
})

function handeyeStepStatus(idx: number): 'finish' | 'process' | 'wait' {
  if (idx === handeyeStep.value) return 'process'
  if (idx === 0 && (hasSnapshot.value || calib.calibrated)) return 'finish'
  if (idx === 1 && allFourPixelsReady.value) return 'finish'
  if (idx === 2 && canSolve.value) return 'finish'
  if (idx === 3 && calib.calibrated) return 'finish'
  return 'wait'
}

function goHandeyeStep(step: number): void {
  if (isHandeyeLocked.value) return
  const target = Math.max(0, Math.min(3, step))
  if (target === 1 && !hasSnapshot.value) {
    message.warning('请先拍摄标定图')
    return
  }
  if (target === 3 && !calib.calibrated) {
    message.warning('请先完成标定解算')
    return
  }
  handeyeStep.value = target
  if (target === 0) {
    showLive.value = true
  } else if (target === 1) {
    showLive.value = false
    const firstMissing = POINT_IDS.find((pid) => calib.points[pid]?.u == null)
    pickingPoint.value = firstMissing ?? 'P1'
  } else if (target === 3) {
    showLive.value = !hasSnapshot.value
    pickingPoint.value = null
  }
}

function onHandeyeStepChange(step: number): void {
  goHandeyeStep(step)
}

function switchTab(tab: CalibTab): void {
  closeMobileSidebar()
  activeTab.value = tab
  void router.replace({ path: '/calibration', query: tab === 'posture' ? {} : { tab } })
}

function switchToEndEffector(): void {
  switchTab('end-effector')
}

function switchToHandeye(): void {
  switchTab('handeye')
}

function onPostureStatusChange(payload: {
  connected: boolean
  configured: boolean
  updated_at?: string | null
}): void {
  postureStatus.connected = payload.connected
  postureStatus.configured = payload.configured
  if (payload.updated_at !== undefined) {
    postureStatus.updated_at = payload.updated_at
  }
}

function onEndEffectorStatusChange(payload: {
  connected: boolean
  calibrated: boolean
  finalized?: boolean
  updated_at?: string | null
}): void {
  eeStatus.connected = payload.connected
  eeStatus.calibrated = payload.calibrated
  eeStatus.finalized = Boolean(payload.finalized && payload.calibrated)
  if (payload.updated_at !== undefined) {
    eeStatus.updated_at = payload.updated_at
  }
}

function triggerCurrentImport(): void {
  if (activeTab.value === 'posture') {
    posturePanelRef.value?.triggerImport(postureImportInput.value)
  } else if (activeTab.value === 'end-effector') {
    triggerEeImportFromHeader()
  } else {
    triggerHandeyeImport()
  }
}

async function exportCurrent(): Promise<void> {
  if (activeTab.value === 'posture') {
    await posturePanelRef.value?.exportPosture()
  } else if (activeTab.value === 'end-effector') {
    await exportEeFromHeader()
  } else {
    await exportHandeye()
  }
}

async function onPostureImportFileChange(ev: Event): Promise<void> {
  await posturePanelRef.value?.handleImportFileChange(ev)
}

function resetPosture(): void {
  void posturePanelRef.value?.resetAll()
}

function triggerEeImportFromHeader(): void {
  eePanelRef.value?.triggerImport(eeHeaderImportInput.value)
}

async function onEeHeaderImportFileChange(ev: Event): Promise<void> {
  await eePanelRef.value?.handleImportFileChange(ev)
}

async function exportEeFromHeader(): Promise<void> {
  eeBusy.value = 'export'
  try {
    await eePanelRef.value?.exportEndEffector()
  } finally {
    eeBusy.value = null
  }
}

function downloadJsonFile(filename: string, data: unknown): void {
  const blob = new Blob([JSON.stringify(data, null, 2)], { type: 'application/json;charset=utf-8' })
  const url = URL.createObjectURL(blob)
  const link = document.createElement('a')
  link.href = url
  link.download = filename
  document.body.appendChild(link)
  link.click()
  document.body.removeChild(link)
  URL.revokeObjectURL(url)
}

function formatFileStamp(): string {
  const d = new Date()
  const pad = (n: number) => String(n).padStart(2, '0')
  return `${d.getFullYear()}${pad(d.getMonth() + 1)}${pad(d.getDate())}-${pad(d.getHours())}${pad(d.getMinutes())}${pad(d.getSeconds())}`
}

async function exportHandeye(): Promise<void> {
  busy.value = 'export'
  try {
    const res = await api<{
      schema: string
      exported_at: string
      calibration: CalibrationStateResponse['calibration']
    }>('/api/calibration/export')
    downloadJsonFile(`so101-handeye-calibration-${formatFileStamp()}.json`, res)
    message.success('已导出手眼标定配置')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

function triggerHandeyeImport(): void {
  modal.confirm({
    title: '导入手眼标定配置',
    content: hasExistingHandeyeData.value
      ? '请选择从本系统导出的手眼标定 .json 文件；检测到当前已有标定数据，选定文件后将进行覆盖二次确认。'
      : '请选择从本系统导出的手眼标定 .json 文件进行恢复。',
    okText: '选择 JSON 文件',
    cancelText: '取消',
    onOk: () => {
      handeyeImportInput.value?.click()
    },
  })
}

async function applyHandeyeImport(parsed: unknown): Promise<void> {
  busy.value = 'import'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>(
      '/api/calibration/import',
      'POST',
      parsed,
    )
    Object.assign(calib, res.calibration)
    verifyPin.value = null
    if (res.calibration.calibrated) {
      handeyeStep.value = 3
      showLive.value = !hasSnapshot.value
      message.success(`手眼标定导入成功（桌面 Z=${res.calibration.surface_z_mm ?? '--'}mm）`)
    } else if (allFourPixelsReady.value) {
      handeyeStep.value = 2
      message.success('已导入手眼标定点像素数据')
    } else {
      handeyeStep.value = 0
      message.success('已导入手眼标定参数')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function onHandeyeImportFileChange(ev: Event): Promise<void> {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return

  let parsed: unknown
  try {
    const text = await file.text()
    parsed = JSON.parse(text)
  } catch {
    message.error('所选文件不是合法的 JSON 格式')
    return
  }

  if (hasExistingHandeyeData.value) {
    modal.confirm({
      title: '确认覆盖已有手眼标定数据？',
      content: `当前已存在手眼标定记录（桌面 Z = ${calib.surface_z_mm ?? '--'} mm），确认使用「${file.name}」覆盖现有结果吗？`,
      okText: '确认覆盖',
      okType: 'danger',
      cancelText: '取消',
      onOk: () => applyHandeyeImport(parsed),
    })
    return
  }

  await applyHandeyeImport(parsed)
}

function resetEndEffector(): void {
  void eePanelRef.value?.resetAll()
}

watch(
  [() => route.path, () => route.query.tab],
  ([path, tab]) => {
    if (path !== '/calibration') return
    if (tab !== undefined && tab !== null && tab !== '') {
      activeTab.value = resolveTab(tab)
    }
  },
)

function pointColor(pid: PointId): string {
  if (handeyeStep.value === 1 && pid === pickingPoint.value) return '#ef4444'
  return pid === 'P0' ? '#16a34a' : '#1677ff'
}

async function fetchState(): Promise<void> {
  try {
    const res = await api<CalibrationStateResponse>('/api/calibration/state')
    Object.assign(calib, res.calibration)
    Object.assign(robot, res.robot)
    setTeachModeLocal(res.robot.teach_mode, res.robot.connected)
    hasSnapshot.value = res.has_snapshot
    if (res.snapshot_ts) snapshotTs.value = res.snapshot_ts
    hasCalibBackup.value = Boolean(res.has_backup)
    if (typeof res.has_home_pose === 'boolean') hasHomePose.value = res.has_home_pose
    if (res.auto6dof) auto6dofState.value = res.auto6dof
  } catch {
    // 轮询静默忽略瞬时网络抖动
  } finally {
    calibLoaded.value = true
  }
}

async function loadCameraSettings(): Promise<void> {
  try {
    const s = await api<SettingsResponse>('/api/settings')
    cameraDevice.value = s.camera_device || ''
    cameraResolution.value = s.camera_resolution || '640x480'
    cameraRotation.value = s.camera_rotation || 0
  } catch {
    // ignore
  }
}

async function saveScanPose(): Promise<void> {
  busy.value = 'save_scan'
  try {
    const res = await api<{ warning?: string }>('/api/calibration/scan-pose/save', 'POST')
    await fetchState()
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success('已保存扫描位')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function gotoScanPose(): Promise<void> {
  busy.value = 'goto_scan'
  try {
    await api('/api/calibration/scan-pose/goto', 'POST')
    await fetchState()
    message.success('已回到扫描位')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function captureSnapshot(): Promise<void> {
  busy.value = 'capture'
  try {
    const res = await api<{
      snapshot_ts: number
      width: number
      height: number
      calibration?: CalibrationStateResponse['calibration']
      warning?: string
    }>('/api/calibration/capture', 'POST')
    snapshotTs.value = res.snapshot_ts
    hasSnapshot.value = true
    showLive.value = false
    verifyPin.value = null
    pickingPoint.value = 'P1'
    if (res.calibration) {
      Object.assign(calib, res.calibration)
    } else {
      await fetchState()
    }
    if (res.warning) {
      message.warning(res.warning, 6)
    } else {
      message.success(`标定图拍摄成功 (${res.width}×${res.height})，请按顺序重新点选 P1~P4 与 P0`)
      goHandeyeStep(1)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

function pointerToImageUv(ev: MouseEvent): { u: number; v: number; natW: number; natH: number } | null {
  const img = snapshotImgEl.value
  if (!img) return null
  const rect = img.getBoundingClientRect()
  const natW = calib.image_width || img.naturalWidth || 640
  const natH = calib.image_height || img.naturalHeight || 480
  const scale = Math.min(rect.width / natW, rect.height / natH)
  const dispW = natW * scale
  const dispH = natH * scale
  const offsetX = (rect.width - dispW) / 2
  const offsetY = (rect.height - dispH) / 2
  const u = (ev.clientX - rect.left - offsetX) / scale
  const v = (ev.clientY - rect.top - offsetY) / scale
  if (u < 0 || u > natW || v < 0 || v > natH) return null
  return { u, v, natW, natH }
}

function onCanvasMouseMove(ev: MouseEvent): void {
  const hit = pointerToImageUv(ev)
  if (!hit) {
    loupe.visible = false
    return
  }
  loupe.visible = true
  loupe.u = hit.u
  loupe.v = hit.v
  loupe.placeRight = hit.u < hit.natW * 0.5
}

function onCanvasMouseLeave(): void {
  loupe.visible = false
}

async function onCanvasClick(ev: MouseEvent): Promise<void> {
  const hit = pointerToImageUv(ev)
  if (!hit) return
  const { u, v } = hit

  if (handeyeStep.value === 1 && pickingPoint.value) {
    const pid = pickingPoint.value
    try {
      const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/pixel', 'POST', {
        point_id: pid,
        u,
        v,
      })
      Object.assign(calib, res.calibration)
      const curIdx = POINT_IDS.indexOf(pid)
      const nextMissing =
        POINT_IDS.slice(curIdx + 1).find((id) => calib.points[id]?.u == null) ??
        POINT_IDS.find((id) => id !== pid && calib.points[id]?.u == null)
      const nextSequential = curIdx >= 0 && curIdx + 1 < POINT_IDS.length ? POINT_IDS[curIdx + 1] : null
      pickingPoint.value = nextMissing ?? nextSequential ?? 'P0'
      message.success(`已记录 ${pid} 像素 (${Math.round(u)}, ${Math.round(v)})`)
    } catch (err) {
      message.error(errorMessage(err))
    }
    return
  }

  if ((handeyeStep.value === 3 || isHandeyeLocked.value) && calib.calibrated) {
    try {
      const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
      verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    } catch (err) {
      message.error(errorMessage(err))
    }
  }
}

async function jogCalib(dxMm: number, dyMm: number, dzMm: number): Promise<void> {
  busy.value = 'jog'
  try {
    const res = await api<{
      commanded: { x_mm: number; y_mm: number; z_mm: number }
      robot?: CalibrationStateResponse['robot']
      blocked?: boolean
    }>('/api/calibration/jog', 'POST', {
      dx_mm: dxMm,
      dy_mm: dyMm,
      dz_mm: dzMm,
    })
    if (res.robot) {
      Object.assign(robot, res.robot)
    }
    if (res.blocked) {
      message.warning('微调到位疑似遇阻，请勿继续向桌面或限位方向下压')
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function flyToPointForRefine(pid: PointId): Promise<void> {
  const pt = calib.points[pid]
  if (!pt || pt.u == null || pt.v == null) return
  busy.value = `fly_${pid}`
  try {
    await api('/api/calibration/verify-goto', 'POST', {
      u: pt.u,
      v: pt.v,
      hover_mm: Math.max(2, recordHoverOffset.value || 5),
    })
    await fetchState()
    message.success(`已飞往 ${pid} 上方，请用下方微调键对准十字中心后点「录入」`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function recordRobotPoint(pid: PointId): Promise<void> {
  busy.value = `robot_${pid}`
  try {
    const hoverOff = robot.teach_mode ? 0 : recordHoverOffset.value
    const res = await api<{
      calibration: CalibrationStateResponse['calibration']
      mode?: string
      warning?: string
    }>('/api/calibration/point/robot', 'POST', {
      point_id: pid,
      hover_offset_mm: hoverOff,
      use_commanded: true,
    })
    Object.assign(calib, res.calibration)
    const modeLabel = res.mode === 'servo' ? '（通电同态）' : ''
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success(`已记录 ${pid} 爪尖坐标${modeLabel}`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function solveAndAdvance(): Promise<void> {
  busy.value = 'solve'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/solve', 'POST')
    Object.assign(calib, res.calibration)
    const warns = res.calibration.diagnostics?.warnings
    if (warns && warns.length > 0) {
      message.warning(`解算完成，检测到 ${warns.length} 项精度提示，请在验收页查看`, 5)
    } else {
      message.success('手眼标定解算完成，可开始飞往验收')
    }
    goHandeyeStep(3)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyGoto(u: number, v: number): Promise<void> {
  busy.value = 'verify'
  try {
    const res = await api<{
      predicted: { x_mm: number; y_mm: number; z_mm: number }
      achieved_err_mm?: number
      warning?: string
    }>('/api/calibration/verify-goto', 'POST', {
      u,
      v,
      hover_mm: hoverMm.value,
    })
    verifyPin.value = { u, v, x_mm: res.predicted.x_mm, y_mm: res.predicted.y_mm }
    const trackInfo = res.achieved_err_mm != null ? `（伺服到位差 ${res.achieved_err_mm} mm）` : ''
    if (res.warning) {
      message.warning(res.warning, 5)
    } else {
      message.success(`已飞往 (${res.predicted.x_mm}, ${res.predicted.y_mm}, ${res.predicted.z_mm}) mm${trackInfo}`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyP0(): Promise<void> {
  const p0 = calib.points.P0
  if (!p0 || p0.u == null || p0.v == null) {
    if (isHandeyeLocked.value) {
      message.warning('本次标定未录入 P0 像素点，可切到「底图」点击任意位置飞往验收')
      return
    }
    if (!hasSnapshot.value) {
      message.warning('请先回到第 1 步拍摄标定图并点选 P0')
      return
    }
    goHandeyeStep(1)
    pickingPoint.value = 'P0'
    message.info('P0 尚未点图，请先在图中点击 P0 十字中心')
    return
  }
  if (hasSnapshot.value) showLive.value = false
  await verifyGoto(p0.u, p0.v)
}

async function runRefineOffset(u: number, v: number): Promise<void> {
  busy.value = 'refine'
  try {
    const res = await api<{
      delta: { dx_mm: number; dy_mm: number; dz_mm: number }
      calibration: CalibrationStateResponse['calibration']
    }>('/api/calibration/refine-offset', 'POST', { u, v })
    Object.assign(calib, res.calibration)
    const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
    verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    message.success(
      `已消除残差 ΔX=${res.delta.dx_mm}mm, ΔY=${res.delta.dy_mm}mm, ΔZ=${res.delta.dz_mm}mm`,
    )
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

function refineOffset(u: number, v: number): void {
  modal.confirm({
    title: '确认以当前实测爪尖位置清零残差？',
    content: '清残差前请先开启「示教模式」，把完全闭合的爪尖轻触所选靶点的桌面十字中心（不要悬停在空中），避免把悬停高度写入桌面 Z。',
    okText: '确认清零',
    cancelText: '取消',
    onOk: () => runRefineOffset(u, v),
  })
}

async function finalizeHandeye(): Promise<void> {
  busy.value = 'finalize'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/finalize', 'POST')
    Object.assign(calib, res.calibration)
    verifyPin.value = null
    showLive.value = !hasSnapshot.value
    message.success('手眼标定已完成并锁定生效')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function resetAll(): Promise<void> {
  busy.value = 'reset'
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/reset', 'POST')
    Object.assign(calib, res.calibration)
    hasSnapshot.value = false
    showLive.value = true
    verifyPin.value = null
    pickingPoint.value = 'P1'
    handeyeStep.value = 0
    message.success('已清空标定数据')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

const handeyePoller = useSmartPoll(fetchState, {
  enabled: () => activeTab.value === 'handeye',
  getIntervalMs: () => (isHandeyeLocked.value ? 3000 : 800),
})

watch(activeTab, (tab) => {
  if (tab === 'handeye') {
    handeyePoller.kick(true)
  } else {
    handeyePoller.pause()
  }
})

onActivated(() => {
  pageActive.value = true
  const qTab = route.query.tab
  if (qTab !== undefined && qTab !== null && qTab !== '') {
    activeTab.value = resolveTab(qTab)
  } else if (activeTab.value !== 'posture') {
    void router.replace({ path: '/calibration', query: { tab: activeTab.value } })
  }
})

onDeactivated(() => {
  pageActive.value = false
})

onMounted(async () => {
  void api<{ configured?: boolean; calibration?: { updated_at?: string | null } | null }>('/api/settings/arm-view')
    .then((res) => {
      onPostureStatusChange({
        connected: robot.connected,
        configured: Boolean(res?.configured ?? res?.calibration),
        updated_at: res?.calibration?.updated_at ?? null,
      })
    })
    .catch(() => {
      // ignore initial posture badge fetch error
    })
    .finally(() => {
      postureLoaded.value = true
    })
  void api<EndEffectorStateResponse>('/api/calibration/end-effector/state')
    .then((res) => {
      if (res?.calibration) {
        onEndEffectorStatusChange({
          connected: Boolean(res.robot?.connected),
          calibrated: Boolean(res.calibration.calibrated),
          finalized: Boolean(res.calibration.finalized),
          updated_at: res.calibration.updated_at ?? null,
        })
      }
    })
    .catch(() => {
      // ignore initial sidebar badge fetch error
    })
    .finally(() => {
      eeLoaded.value = true
    })
  await Promise.all([loadCameraSettings(), fetchState()])
  if (calib.calibrated) {
    handeyeStep.value = 3
    showLive.value = !hasSnapshot.value
  } else if (allFourPixelsReady.value) {
    handeyeStep.value = 2
    showLive.value = false
  } else if (hasSnapshot.value) {
    handeyeStep.value = 1
    showLive.value = false
    const firstMissing = POINT_IDS.find((pid) => calib.points[pid]?.u == null)
    pickingPoint.value = firstMissing ?? 'P1'
  } else {
    handeyeStep.value = 0
    showLive.value = true
  }
  handeyePoller.start(false)
})
</script>

<style scoped>
/* 全屏无卡片分栏工作区：左侧轻灰导航栏 + 右侧纯白画布 */
.calib-workspace {
  display: grid;
  grid-template-columns: 236px minmax(0, 1fr);
  min-height: calc(100vh - 58px);
  background: #ffffff;
}

.calib-sidebar {
  position: sticky;
  top: 58px;
  align-self: start;
  height: calc(100vh - 58px);
  padding: 20px 12px;
  background: #f8f9fb;
  border-right: 1px solid rgba(15, 23, 42, 0.065);
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.rail-label {
  padding: 0 10px 8px;
  font-size: 11.5px;
  font-weight: 600;
  color: #94a3b8;
  letter-spacing: 0.03em;
}

.sidebar-nav-item {
  width: 100%;
  text-align: left;
  border: none;
  background: transparent;
  padding: 9px 10px;
  border-radius: 9px;
  cursor: pointer;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  transition: background-color 0.14s ease, box-shadow 0.14s ease;
}

.sidebar-nav-item:hover {
  background: rgba(15, 23, 42, 0.045);
}

.sidebar-nav-item.active {
  background: #ffffff;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.06);
}

.nav-item-main {
  display: inline-flex;
  align-items: center;
  gap: 8px;
}

.nav-step-num {
  width: 18px;
  height: 18px;
  border-radius: 50%;
  background: #e2e8f0;
  color: #475569;
  font-size: 11px;
  font-weight: 700;
  line-height: 1;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  flex-shrink: 0;
}

.nav-step-num.ok {
  background: #dcfce7;
  color: #059669;
}

.nav-step-num.warn {
  background: #fef3c7;
  color: #d97706;
}

.order-alert {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 9px 14px;
  border-radius: 10px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  background: #f8fafc;
  color: #475569;
  font-size: 12.5px;
  line-height: 1.5;
}

.order-alert.warn {
  border-color: rgba(217, 119, 6, 0.25);
  background: #fffbeb;
  color: #92400e;
}

.order-alert-text {
  flex: 1;
  min-width: 0;
}

.diag-warn-box {
  margin-top: 12px;
  padding: 10px 12px;
  border-radius: 10px;
  border: 1px solid rgba(217, 119, 6, 0.25);
  background: #fffbeb;
  color: #92400e;
  font-size: 12px;
  line-height: 1.55;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.diag-warn-item::before {
  content: '· ';
  font-weight: 700;
}

.nav-item-title {
  font-size: 13.5px;
  font-weight: 500;
  color: #334155;
}

.sidebar-nav-item.active .nav-item-title {
  font-weight: 600;
  color: #0f172a;
}

.status-text {
  font-size: 11px;
  color: #94a3b8;
}

.status-text.ok { color: #059669; }
.status-text.warn { color: #d97706; }

.sidebar-footer {
  margin-top: auto;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.sidebar-io-row {
  display: grid;
  grid-template-columns: repeat(2, minmax(0, 1fr));
  gap: 6px;
}

.sidebar-action-btn {
  width: 100%;
  height: 32px;
  padding: 0 10px;
  border: 1px solid rgba(15, 23, 42, 0.08);
  border-radius: 8px;
  background: #ffffff;
  color: #334155;
  font-size: 12.5px;
  font-weight: 500;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 6px;
  cursor: pointer;
  transition: background-color 0.14s ease, border-color 0.14s ease, color 0.14s ease;
}

.sidebar-action-btn:hover:not(:disabled) {
  background: #f1f5f9;
  border-color: rgba(15, 23, 42, 0.16);
  color: #0f172a;
}

.sidebar-action-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

.sidebar-action-btn.danger {
  background: transparent;
  border-color: transparent;
  color: #dc2626;
}

.sidebar-action-btn.danger:hover:not(:disabled) {
  background: #fef2f2;
  border-color: rgba(220, 38, 38, 0.18);
  color: #b91c1c;
}

.calib-shell-content {
  min-width: 0;
  padding: 28px 40px 44px;
  background: #ffffff;
}

/* 彻底剥离 ant-card 边框与阴影，改为纯白平面排版 */
.calib-shell-content :deep(.ant-card) {
  background: transparent !important;
  border: none !important;
  border-radius: 0 !important;
  box-shadow: none !important;
}

.calib-shell-content :deep(.ant-card-head) {
  padding: 0 0 12px !important;
  min-height: auto !important;
  border-bottom: 1px solid rgba(15, 23, 42, 0.06) !important;
}

.calib-shell-content :deep(.ant-card-head-title) {
  padding: 0 !important;
}

.calib-shell-content :deep(.ant-card-extra) {
  padding: 0 !important;
}

.calib-shell-content :deep(.ant-card-body) {
  padding: 16px 0 0 !important;
}

.done-badge {
  font-size: 11.5px;
  font-weight: 500;
  padding: 2px 8px;
  border-radius: 999px;
  background: #ecfdf5;
  color: #059669;
}

.result-grid.two {
  grid-template-columns: repeat(2, minmax(0, 1fr));
}

.calib-page,
.ee-tab-wrap {
  max-width: 1120px;
  display: flex;
  flex-direction: column;
  gap: 20px;
}

.locked-note {
  margin-top: 16px;
  padding: 11px 14px;
  border-radius: 10px;
  background: #f8f9fb;
  font-size: 12.5px;
  color: #475569;
  line-height: 1.55;
}

.hidden-file-input {
  display: none;
}

.step-card {
  padding-bottom: 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.06) !important;
}

.step-card :deep(.ant-card-body) {
  padding: 0 !important;
}

.clickable-steps :deep(.ant-steps-item) {
  cursor: pointer;
}

.calib-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 380px;
  gap: 32px;
  align-items: start;
}

.control-col {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  letter-spacing: -0.01em;
}

.live-tcp {
  font-size: 11.5px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.pick-banner {
  font-size: 12px;
  color: #dc2626;
  background: #fef2f2;
  padding: 2px 8px;
  border-radius: 999px;
}

.stage-wrap {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border-radius: 12px;
  overflow: hidden;
  display: flex;
  align-items: center;
  justify-content: center;
}

.stage-wrap.interactive {
  cursor: crosshair;
}

.stage-img {
  width: 100%;
  height: 100%;
  object-fit: contain;
  display: block;
  user-select: none;
}

.overlay-svg {
  position: absolute;
  inset: 0;
  width: 100%;
  height: 100%;
  pointer-events: none;
}

.stage-empty {
  color: #94a3b8;
  font-size: 13px;
}

.step-actions-vertical {
  display: flex;
  flex-direction: column;
  gap: 10px;
}

.action-item {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  padding: 13px 14px;
  border-radius: 10px;
  background: #f8f9fb;
}

.action-meta {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 13px;
  color: #0f172a;
}

.verify-bar {
  margin-top: 12px;
  padding: 9px 12px;
  border-radius: 10px;
  background: #f8f9fb;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-size: 12px;
}

.verify-coord {
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.btn-row {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
}

.verify-actions {
  margin-top: 16px;
}

.step-guide-tip {
  margin-bottom: 10px;
  padding: 9px 11px;
  border-radius: 9px;
  background: #f8f9fb;
  color: #475569;
  font-size: 12px;
  line-height: 1.55;
}

.point-list {
  display: flex;
  flex-direction: column;
  gap: 6px;
}

.point-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 10px 12px;
  border: 1px solid transparent;
  border-radius: 10px;
  background: #f8f9fb;
  transition: border-color 0.15s ease, background-color 0.15s ease;
}

.point-row.picking {
  border-color: rgba(239, 68, 68, 0.35);
  background: #fef2f2;
}

.point-row.recorded {
  background: #f8f9fb;
}

.pt-id {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 72px;
}

.pt-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
}

.pt-hint {
  font-size: 11px;
  color: #94a3b8;
}

.pt-vals {
  display: flex;
  flex-direction: column;
  gap: 2px;
  flex: 1;
  font-size: 12px;
  color: #94a3b8;
  font-variant-numeric: tabular-nums;
}

.pt-val.ok {
  color: #0f172a;
  font-weight: 500;
}

.result-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 10px;
}

.res-box {
  padding: 12px 14px;
  border-radius: 10px;
  background: #f8f9fb;
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.res-k {
  font-size: 11.5px;
  color: #64748b;
}

.res-v {
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
}

.res-v.good {
  color: #059669;
}

.offset-summary {
  margin-top: 10px;
  padding: 8px 12px;
  border-radius: 10px;
  background: #f0f9ff;
  font-size: 12px;
  color: #0369a1;
  font-variant-numeric: tabular-nums;
}

.wizard-footer {
  margin-top: 18px;
  padding-top: 14px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

.wizard-footer.end {
  justify-content: flex-end;
}

.pixel-loupe {
  position: absolute;
  top: 10px;
  width: 120px;
  height: 120px;
  border-radius: 50%;
  border: 2px solid rgba(15, 23, 42, 0.85);
  box-shadow: 0 6px 20px rgba(15, 23, 42, 0.28);
  background-repeat: no-repeat;
  background-color: #0f172a;
  pointer-events: none;
  z-index: 8;
  overflow: hidden;
}

.pixel-loupe.pos-left { left: 10px; }
.pixel-loupe.pos-right { right: 10px; }

.loupe-cross-h,
.loupe-cross-v {
  position: absolute;
  background: rgba(239, 68, 68, 0.92);
  pointer-events: none;
}

.loupe-cross-h {
  left: 0;
  right: 0;
  top: 50%;
  height: 1px;
  transform: translateY(-0.5px);
}

.loupe-cross-v {
  top: 0;
  bottom: 0;
  left: 50%;
  width: 1px;
  transform: translateX(-0.5px);
}

.loupe-coord {
  position: absolute;
  left: 50%;
  bottom: 4px;
  transform: translateX(-50%);
  padding: 1px 6px;
  border-radius: 999px;
  background: rgba(15, 23, 42, 0.78);
  color: #f8fafc;
  font-size: 10px;
  font-variant-numeric: tabular-nums;
  white-space: nowrap;
}

.pt-mode-tag {
  font-size: 10.5px;
  padding: 0 5px;
  border-radius: 4px;
  line-height: 17px;
  background: #f1f5f9;
  color: #64748b;
}

.pt-mode-tag.servo {
  background: #ecfdf5;
  color: #059669;
  font-weight: 500;
}

.pt-actions {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  flex-shrink: 0;
}

.servo-jog-box {
  margin-top: 12px;
  padding: 10px 12px;
  border-radius: 10px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.08);
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.servo-jog-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

.servo-jog-title {
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
}

.servo-jog-opts {
  display: inline-flex;
  align-items: center;
  gap: 6px;
}

.step-pills {
  display: inline-flex;
  background: #e2e8f0;
  border-radius: 6px;
  padding: 2px;
  gap: 2px;
}

.step-pill {
  border: none;
  background: transparent;
  color: #475569;
  font-size: 11px;
  padding: 2px 7px;
  border-radius: 5px;
  cursor: pointer;
}

.step-pill.active {
  background: #ffffff;
  color: #0f172a;
  font-weight: 600;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.1);
}

.servo-jog-hint {
  font-size: 11.5px;
  color: #64748b;
}

.servo-jog-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 6px;
}

@media (max-width: 1080px) {
  .calib-layout {
    grid-template-columns: 1fr;
    gap: 24px;
  }
}

@media (max-width: 900px) {
  .calib-workspace {
    grid-template-columns: minmax(0, 1fr);
  }
  .calib-sidebar .rail-label {
    display: none;
  }
  .calib-shell-content {
    min-width: 0;
    padding: 16px 12px 28px;
  }
}

@media (max-width: 768px) {
  .calib-shell-content {
    padding: 12px 10px 24px;
  }
  .calib-layout {
    gap: 14px;
  }
  .wizard-footer {
    gap: 8px;
    flex-wrap: wrap;
  }
}
</style>
