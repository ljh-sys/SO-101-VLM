<template>
  <AppHeader
    :connected="headerConnected"
    :status-text="headerStatusText"
  >
    <a-popconfirm
      v-if="activeTab === 'handeye'"
      title="确认清空当前手眼标定参数与采点数据？"
      ok-text="确认清空"
      cancel-text="取消"
      ok-type="danger"
      @confirm="resetAll"
    >
      <a-tooltip title="清空手眼标定">
        <a-button
          size="small"
          shape="circle"
          danger
          ghost
          :loading="busy === 'reset'"
        >
          <template #icon><DeleteOutlined /></template>
        </a-button>
      </a-tooltip>
    </a-popconfirm>
    <a-popconfirm
      v-else
      title="确认将末端夹爪与 TCP 标定恢复为出厂默认值？"
      ok-text="确认恢复"
      cancel-text="取消"
      ok-type="danger"
      @confirm="resetEndEffector"
    >
      <a-tooltip title="恢复末端默认标定">
        <a-button
          size="small"
          shape="circle"
          danger
          ghost
        >
          <template #icon><UndoOutlined /></template>
        </a-button>
      </a-tooltip>
    </a-popconfirm>
  </AppHeader>

  <main class="page calib-shell">
    <div class="calib-shell-layout">
      <aside class="calib-sidebar">
        <div class="sidebar-group-label">标定模块</div>
        <button
          type="button"
          class="sidebar-nav-item"
          :class="{ active: activeTab === 'handeye' }"
          @click="switchTab('handeye')"
        >
          <div class="nav-item-top">
            <span class="nav-item-title">手眼标定</span>
            <span class="status-tag" :class="calib.calibrated ? 'ok' : 'idle'">
              {{ calib.calibrated ? '已标定' : '未标定' }}
            </span>
          </div>
          <span class="nav-item-sub">
            {{ calib.calibrated ? `Z ${calib.surface_z_mm ?? '--'}mm · 误差 ${calib.mean_error_mm ?? '--'}mm` : '相机像素与桌面空间映射' }}
          </span>
        </button>

        <button
          type="button"
          class="sidebar-nav-item"
          :class="{ active: activeTab === 'end-effector' }"
          @click="switchTab('end-effector')"
        >
          <div class="nav-item-top">
            <span class="nav-item-title">末端标定</span>
            <span class="status-tag" :class="eeStatus.calibrated ? 'ok' : 'idle'">
              {{ eeStatus.calibrated ? '已标定' : '默认' }}
            </span>
          </div>
          <span class="nav-item-sub">
            {{ eeSummary.calibrated ? `行程 ${eeSummary.closeTick}~${eeSummary.openTick} · Z ${eeSummary.tipZ.toFixed(1)}mm` : '夹爪行程与指尖 TCP 偏置' }}
          </span>
        </button>
      </aside>

      <div class="calib-shell-content">
        <!-- 手眼标定：4 步分步向导 -->
        <div v-if="activeTab === 'handeye'" class="calib-page">
          <section class="summary-bar">
            <div class="summary-left">
              <div class="summary-title-row">
                <span class="summary-title">手眼标定结果</span>
                <span class="summary-badge" :class="calib.calibrated ? 'ok' : 'idle'">
                  <span class="badge-dot" />
                  {{ calib.calibrated ? '已生效' : '未完成解算' }}
                </span>
                <span v-if="calib.updated_at" class="summary-time">
                  更新于 {{ calib.updated_at }}
                </span>
              </div>
              <div class="summary-chips">
                <span class="metric-chip">
                  桌面 Z <strong>{{ calib.surface_z_mm != null ? `${calib.surface_z_mm} mm` : '--' }}</strong>
                </span>
                <span class="metric-chip">
                  拟合误差 <strong>{{ calib.mean_error_mm != null ? `${calib.mean_error_mm} mm` : '--' }}</strong>
                </span>
                <span v-if="calib.check_error_mm != null" class="metric-chip">
                  P0 检验 <strong>{{ calib.check_error_mm }} mm</strong>
                </span>
                <span class="metric-chip">
                  扫描位 <strong>{{ calib.scan_ticks ? '已记录' : '未记录' }}</strong>
                </span>
              </div>
            </div>
            <div class="summary-actions">
              <input
                ref="handeyeImportInput"
                type="file"
                accept=".json,application/json"
                class="hidden-file-input"
                @change="onHandeyeImportFileChange"
              >
              <a-tooltip title="从本地 JSON 文件导入手眼标定参数">
                <a-button
                  size="small"
                  :loading="busy === 'import'"
                  @click="triggerHandeyeImport"
                >
                  <template #icon><UploadOutlined /></template>
                  导入
                </a-button>
              </a-tooltip>
              <a-tooltip title="将当前手眼标定参数导出为 JSON 文件">
                <a-button
                  size="small"
                  type="primary"
                  ghost
                  :loading="busy === 'export'"
                  @click="exportHandeye"
                >
                  <template #icon><DownloadOutlined /></template>
                  导出
                </a-button>
              </a-tooltip>
            </div>
          </section>

          <a-card :bordered="false" size="small" class="step-card">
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

          <!-- 第 1 步：扫描位与拍图 -->
          <div v-if="handeyeStep === 0" class="calib-layout">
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
                  >
                  <div v-else class="stage-empty">
                    未配置腕部相机，请先前往 <RouterLink to="/camera">相机</RouterLink> 页面选择设备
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
                      <a-tooltip title="保存当前姿态为扫描位">
                        <a-button
                          size="small"
                          shape="circle"
                          type="primary"
                          :disabled="!robot.connected"
                          :loading="busy === 'save_scan'"
                          @click="saveScanPose"
                        >
                          <template #icon><SaveOutlined /></template>
                        </a-button>
                      </a-tooltip>
                      <a-tooltip title="回到已保存扫描位">
                        <a-button
                          size="small"
                          shape="circle"
                          :disabled="!robot.connected || !calib.scan_ticks || robot.teach_mode"
                          :loading="busy === 'goto_scan'"
                          @click="gotoScanPose"
                        >
                          <template #icon><AimOutlined /></template>
                        </a-button>
                      </a-tooltip>
                    </a-space>
                  </div>

                  <div class="action-item">
                    <div class="action-meta">
                      <strong>② 拍摄标定图</strong>
                      <span class="live-tcp">{{ hasSnapshot ? `${calib.image_width}×${calib.image_height} px` : '确保桌面 4 个角点完整入镜' }}</span>
                    </div>
                    <a-tooltip title="拍摄标定图">
                      <a-button
                        size="small"
                        shape="circle"
                        type="primary"
                        :loading="busy === 'capture'"
                        @click="captureSnapshot"
                      >
                        <template #icon><CameraOutlined /></template>
                      </a-button>
                    </a-tooltip>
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

                <div class="stage-wrap interactive" @click="onCanvasClick">
                  <img
                    ref="snapshotImgEl"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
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
                    <a-tooltip :title="`在左侧图中点选 ${pid} 中心`">
                      <a-button
                        size="small"
                        shape="circle"
                        :type="pickingPoint === pid ? 'primary' : 'default'"
                        @click="pickingPoint = pid"
                      >
                        <template #icon><AimOutlined /></template>
                      </a-button>
                    </a-tooltip>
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
                    <a-tooltip :title="`录入当前爪尖坐标到 ${pid}`">
                      <a-button
                        size="small"
                        shape="circle"
                        type="primary"
                        :disabled="!robot.connected"
                        :loading="busy === `robot_${pid}`"
                        @click="recordRobotPoint(pid)"
                      >
                        <template #icon><PushpinOutlined /></template>
                      </a-button>
                    </a-tooltip>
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
                  >
                  <div v-else class="stage-empty">未配置腕部相机</div>
                </div>
                <div v-else class="stage-wrap interactive" @click="onCanvasClick">
                  <img
                    ref="snapshotImgEl"
                    :src="snapshotUrl"
                    alt="手眼标定图"
                    class="stage-img"
                    draggable="false"
                  >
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
                      <a-select-option :value="5">悬停 +5mm</a-select-option>
                      <a-select-option :value="10">悬停 +10mm</a-select-option>
                      <a-select-option :value="15">悬停 +15mm</a-select-option>
                    </a-select>
                    <a-tooltip title="飞往预测点验收">
                      <a-button
                        size="small"
                        shape="circle"
                        type="primary"
                        :disabled="!robot.connected || robot.teach_mode"
                        :loading="busy === 'verify'"
                        @click="verifyGoto(verifyPin.u, verifyPin.v)"
                      >
                        <template #icon><SendOutlined /></template>
                      </a-button>
                    </a-tooltip>
                    <a-tooltip title="以当前爪尖位置消除残差">
                      <a-button
                        size="small"
                        shape="circle"
                        :disabled="!robot.connected"
                        :loading="busy === 'refine'"
                        @click="refineOffset(verifyPin.u, verifyPin.v)"
                      >
                        <template #icon><CompassOutlined /></template>
                      </a-button>
                    </a-tooltip>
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
                    <span class="res-k">拟合误差</span>
                    <span class="res-v">{{ calib.mean_error_mm ?? '--' }} mm</span>
                  </div>
                  <div class="res-box">
                    <span class="res-k">P0 检验误差</span>
                    <span class="res-v" :class="{ good: (calib.check_error_mm ?? 99) < 3.5 }">
                      {{ calib.check_error_mm != null ? `${calib.check_error_mm} mm` : '未录 P0' }}
                    </span>
                  </div>
                </div>

                <div v-if="hasOffsetCorrection" class="offset-summary">
                  已补偿残差：ΔX={{ calib.offset_dx_mm }} · ΔY={{ calib.offset_dy_mm }} · ΔZ={{ calib.offset_dz_mm }} mm
                </div>

                <div v-if="!hasSnapshot && calib.calibrated" class="import-hint">
                  已载入历史/导入手眼标定参数：可直接点击下方「飞往 P0 验收」，或回第 1 步重拍底图。
                </div>

                <div v-if="recordedPointsCount > 0" class="points-digest">
                  <div class="digest-title">标定点明细 ({{ recordedPointsCount }}/5)</div>
                  <div v-for="pid in POINT_IDS" :key="pid" class="digest-row">
                    <span class="digest-id">
                      <span class="pt-dot" :style="{ background: pid === 'P0' ? '#16a34a' : '#1677ff' }" />
                      {{ pid }}
                    </span>
                    <span class="digest-uv">
                      {{ calib.points[pid]?.u != null ? `${Math.round(calib.points[pid].u!)},${Math.round(calib.points[pid].v!)}` : '--' }}
                    </span>
                    <span class="digest-xy">
                      {{
                        calib.points[pid]?.x_mm != null
                          ? `(${calib.points[pid].x_mm}, ${calib.points[pid].y_mm}, ${calib.points[pid].z_mm})`
                          : '--'
                      }}
                    </span>
                  </div>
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
                  <a-button @click="goHandeyeStep(2)">上一步：修改采点</a-button>
                  <a-button @click="goHandeyeStep(0)">重新拍图</a-button>
                </div>
              </a-card>
            </aside>
          </div>
        </div>

        <!-- 末端标定：3 步分步向导 -->
        <EndEffectorCalibPanel
          v-else
          ref="eePanelRef"
          @status-change="onEndEffectorStatusChange"
          @go-handeye="switchToHandeye"
        />
      </div>
    </div>
  </main>
</template>

<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, reactive, ref, watch } from 'vue'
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
  Tooltip as ATooltip,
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
import { useTeachMode } from '../composables/useTeachMode'
import { api, errorMessage } from '../api'
import type { CalibrationStateResponse, EndEffectorStateResponse, SettingsResponse } from '../types'

type CalibTab = 'handeye' | 'end-effector'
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
const { message } = AntApp.useApp()
const { setTeachModeLocal } = useTeachMode()

const activeTab = ref<CalibTab>(route.query.tab === 'end-effector' ? 'end-effector' : 'handeye')
const eePanelRef = ref<InstanceType<typeof EndEffectorCalibPanel> | null>(null)
const handeyeImportInput = ref<HTMLInputElement | null>(null)
const eeStatus = reactive({ connected: false, calibrated: false })
const eeSummary = reactive({
  calibrated: false,
  openTick: 2850,
  closeTick: 1450,
  tipZ: -98.1,
})

const handeyeStep = ref(0)
const showLive = ref(true)
const pickingPoint = ref<PointId | null>('P1')
const hasSnapshot = ref(false)
const snapshotTs = ref(0)
const hoverMm = ref(10)
const busy = ref<string | null>(null)
const cameraDevice = ref('')
const cameraResolution = ref('640x480')
const cameraRotation = ref(0)
const snapshotImgEl = ref<HTMLImageElement | null>(null)
const verifyPin = ref<{ u: number; v: number; x_mm: number; y_mm: number } | null>(null)

let pollTimer: number | null = null

const calib = reactive<CalibrationStateResponse['calibration']>({
  calibrated: false,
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

const headerConnected = computed(() =>
  activeTab.value === 'handeye' ? robot.connected : eeStatus.connected,
)

const headerStatusText = computed(() => {
  if (activeTab.value === 'end-effector') {
    if (eeStatus.calibrated) return '已完成末端标定'
    return eeStatus.connected ? '串口已连接' : '未连接'
  }
  if (calib.calibrated) return '已完成手眼标定'
  return robot.connected ? '串口已连接' : '未连接'
})

const liveStreamUrl = computed(() => {
  if (!cameraDevice.value) return ''
  const [w, h] = cameraResolution.value.split('x').map(Number)
  return `/api/camera/stream?device=${encodeURIComponent(cameraDevice.value)}&width=${w || 640}&height=${h || 480}&fps=30&rotate=${cameraRotation.value}`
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
  activeTab.value = tab
  void router.replace({ path: '/calibration', query: tab === 'handeye' ? {} : { tab } })
}

function switchToHandeye(): void {
  switchTab('handeye')
}

function onEndEffectorStatusChange(payload: {
  connected: boolean
  calibrated: boolean
  open_tick?: number
  close_tick?: number
  tip_z_mm?: number
}): void {
  eeStatus.connected = payload.connected
  eeStatus.calibrated = payload.calibrated
  eeSummary.calibrated = payload.calibrated
  if (payload.open_tick != null) eeSummary.openTick = payload.open_tick
  if (payload.close_tick != null) eeSummary.closeTick = payload.close_tick
  if (payload.tip_z_mm != null) eeSummary.tipZ = payload.tip_z_mm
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
  handeyeImportInput.value?.click()
}

async function onHandeyeImportFileChange(ev: Event): Promise<void> {
  const input = ev.target as HTMLInputElement
  const file = input.files?.[0]
  input.value = ''
  if (!file) return

  busy.value = 'import'
  try {
    const text = await file.text()
    let parsed: unknown
    try {
      parsed = JSON.parse(text)
    } catch {
      message.error('所选文件不是合法的 JSON 格式')
      return
    }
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

function resetEndEffector(): void {
  void eePanelRef.value?.resetAll()
}

watch(
  () => route.query.tab,
  (tab) => {
    activeTab.value = tab === 'end-effector' ? 'end-effector' : 'handeye'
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
  } catch {
    // 轮询静默忽略瞬时网络抖动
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
    await api('/api/calibration/scan-pose/save', 'POST')
    await fetchState()
    message.success('已保存扫描位')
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
    const res = await api<{ snapshot_ts: number; width: number; height: number }>('/api/calibration/capture', 'POST')
    snapshotTs.value = res.snapshot_ts
    hasSnapshot.value = true
    showLive.value = false
    await fetchState()
    message.success(`标定图拍摄成功 (${res.width}×${res.height})`)
    goHandeyeStep(1)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function onCanvasClick(ev: MouseEvent): Promise<void> {
  const img = snapshotImgEl.value
  if (!img) return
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
  if (u < 0 || u > natW || v < 0 || v > natH) return

  if (handeyeStep.value === 1 && pickingPoint.value) {
    const pid = pickingPoint.value
    try {
      const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/pixel', 'POST', {
        point_id: pid,
        u,
        v,
      })
      Object.assign(calib, res.calibration)
      const nextMissing = POINT_IDS.find((id) => id !== pid && calib.points[id]?.u == null)
      pickingPoint.value = nextMissing ?? 'P0'
      message.success(`已记录 ${pid} 像素 (${Math.round(u)}, ${Math.round(v)})`)
    } catch (err) {
      message.error(errorMessage(err))
    }
    return
  }

  if (handeyeStep.value === 3 && calib.calibrated) {
    try {
      const pred = await api<{ x_mm: number; y_mm: number }>('/api/calibration/predict', 'POST', { u, v })
      verifyPin.value = { u, v, x_mm: pred.x_mm, y_mm: pred.y_mm }
    } catch (err) {
      message.error(errorMessage(err))
    }
  }
}

async function recordRobotPoint(pid: PointId): Promise<void> {
  busy.value = `robot_${pid}`
  try {
    const res = await api<{ calibration: CalibrationStateResponse['calibration'] }>('/api/calibration/point/robot', 'POST', {
      point_id: pid,
    })
    Object.assign(calib, res.calibration)
    message.success(`已记录 ${pid} 爪尖坐标`)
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
    message.success('手眼标定解算完成，可开始飞往验收')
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
    const res = await api<{ predicted: { x_mm: number; y_mm: number; z_mm: number } }>('/api/calibration/verify-goto', 'POST', {
      u,
      v,
      hover_mm: hoverMm.value,
    })
    verifyPin.value = { u, v, x_mm: res.predicted.x_mm, y_mm: res.predicted.y_mm }
    message.success(`已飞往 (${res.predicted.x_mm}, ${res.predicted.y_mm}, ${res.predicted.z_mm}) mm`)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    busy.value = null
  }
}

async function verifyP0(): Promise<void> {
  const p0 = calib.points.P0
  if (!p0 || p0.u == null || p0.v == null) {
    if (!hasSnapshot.value) {
      message.warning('请先回到第 1 步拍摄标定图并点选 P0')
      return
    }
    goHandeyeStep(1)
    pickingPoint.value = 'P0'
    message.info('P0 尚未点图，请先在图中点击 P0 十字中心')
    return
  }
  showLive.value = false
  await verifyGoto(p0.u, p0.v)
}

async function refineOffset(u: number, v: number): Promise<void> {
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

onMounted(async () => {
  void api<EndEffectorStateResponse>('/api/calibration/end-effector/state')
    .then((res) => {
      if (res?.calibration) {
        onEndEffectorStatusChange({
          connected: Boolean(res.robot?.connected),
          calibrated: Boolean(res.calibration.calibrated),
          open_tick: res.calibration.open_tick,
          close_tick: res.calibration.close_tick,
          tip_z_mm: res.calibration.tip_z_mm,
        })
      }
    })
    .catch(() => {
      // ignore initial sidebar badge fetch error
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
  pollTimer = window.setInterval(() => {
    if (activeTab.value === 'handeye') {
      void fetchState()
    }
  }, 600)
})

onBeforeUnmount(() => {
  if (pollTimer !== null) window.clearInterval(pollTimer)
})
</script>

<style scoped>
.calib-shell {
  max-width: 1400px;
}

.calib-shell-layout {
  display: grid;
  grid-template-columns: 204px minmax(0, 1fr);
  gap: 16px;
  align-items: start;
}

.calib-sidebar {
  position: sticky;
  top: 72px;
  padding: 10px;
  border: 1px solid var(--border);
  border-radius: 16px;
  background: var(--surface);
  box-shadow: var(--shadow-surface);
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.sidebar-group-label {
  padding: 2px 6px 4px;
  font-size: 11px;
  font-weight: 600;
  color: var(--text-tertiary);
  letter-spacing: 0.04em;
}

.sidebar-nav-item {
  position: relative;
  width: 100%;
  text-align: left;
  border: 1px solid transparent;
  background: transparent;
  padding: 10px 12px;
  border-radius: 12px;
  cursor: pointer;
  display: flex;
  flex-direction: column;
  gap: 4px;
  transition: background-color 0.16s ease, border-color 0.16s ease, transform 0.12s ease;
}

.sidebar-nav-item:hover {
  background: rgba(22, 119, 255, 0.05);
}

.sidebar-nav-item:active {
  transform: scale(0.98);
}

.sidebar-nav-item.active {
  background: linear-gradient(135deg, #eef5ff 0%, #e8f1ff 100%);
  border-color: rgba(22, 119, 255, 0.22);
}

.nav-item-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 6px;
}

.nav-item-title {
  font-size: 13.5px;
  font-weight: 600;
  color: var(--text);
}

.sidebar-nav-item.active .nav-item-title {
  color: var(--primary);
}

.status-tag {
  font-size: 10.5px;
  font-weight: 600;
  padding: 1px 7px;
  border-radius: 999px;
}

.status-tag.ok {
  background: #dcfce7;
  color: #15803d;
}

.status-tag.idle {
  background: var(--surface-muted);
  color: var(--text-tertiary);
}

.nav-item-sub {
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
  line-height: 1.35;
}

.calib-shell-content {
  min-width: 0;
}

.calib-page {
  display: flex;
  flex-direction: column;
  gap: 14px;
}

.summary-bar {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  flex-wrap: wrap;
  padding: 12px 16px;
  border-radius: 16px;
  background: var(--surface);
  border: 1px solid var(--border);
  box-shadow: var(--shadow-surface);
}

.summary-left {
  display: flex;
  flex-direction: column;
  gap: 6px;
  min-width: 0;
}

.summary-title-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.summary-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--text);
}

.summary-badge {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  padding: 2px 9px;
  border-radius: 999px;
  font-size: 11.5px;
  font-weight: 600;
}

.summary-badge.ok {
  background: #dcfce7;
  color: #15803d;
}

.summary-badge.idle {
  background: var(--surface-muted);
  color: var(--text-secondary);
}

.badge-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: currentColor;
}

.summary-time {
  font-size: 11.5px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.summary-chips {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.metric-chip {
  font-size: 12px;
  color: var(--text-secondary);
  background: var(--surface-muted);
  border: 1px solid var(--border);
  padding: 2px 9px;
  border-radius: 8px;
  font-variant-numeric: tabular-nums;
}

.metric-chip strong {
  color: var(--text);
  font-weight: 600;
  margin-left: 3px;
}

.summary-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.hidden-file-input {
  display: none;
}

.step-card :deep(.ant-card-body) {
  padding: 12px 16px;
}

.clickable-steps :deep(.ant-steps-item) {
  cursor: pointer;
}

.calib-layout {
  display: grid;
  grid-template-columns: minmax(0, 1fr) 400px;
  gap: 16px;
  align-items: start;
}

.control-col {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.head-row {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-wrap: wrap;
}

.card-title {
  font-size: 14px;
  font-weight: 600;
  color: var(--text);
}

.live-tcp {
  font-size: 11px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.pick-banner {
  font-size: 12px;
  color: #dc2626;
  background: #fef2f2;
  padding: 2px 8px;
  border-radius: 6px;
}

.stage-wrap {
  position: relative;
  width: 100%;
  aspect-ratio: 4 / 3;
  background: #0f172a;
  border-radius: 8px;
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
  gap: 10px;
  padding: 12px;
  border: 1px solid var(--border);
  border-radius: 8px;
}

.action-meta {
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-size: 13px;
}

.verify-bar {
  margin-top: 10px;
  padding: 8px 12px;
  border-radius: 8px;
  background: #f5f3ff;
  border: 1px solid #ddd6fe;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
  font-size: 12px;
}

.verify-coord {
  color: var(--text);
  font-variant-numeric: tabular-nums;
}

.btn-row {
  display: flex;
  gap: 8px;
  flex-wrap: wrap;
}

.verify-actions {
  margin-top: 14px;
}

.point-list {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.point-row {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  padding: 9px 11px;
  border: 1px solid var(--border);
  border-radius: 10px;
  background: var(--surface);
  transition: border-color 0.15s ease, background-color 0.15s ease;
}

.point-row.picking {
  border-color: #ef4444;
  background: #fef2f2;
}

.point-row.recorded {
  background: #f8fafc;
}

.pt-id {
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 72px;
}

.pt-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
}

.pt-hint {
  font-size: 11px;
  color: var(--text-tertiary);
}

.pt-vals {
  display: flex;
  flex-direction: column;
  gap: 2px;
  flex: 1;
  font-size: 12px;
  color: var(--text-tertiary);
  font-variant-numeric: tabular-nums;
}

.pt-val.ok {
  color: var(--text);
  font-weight: 500;
}

.result-grid {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px;
}

.res-box {
  padding: 10px 8px;
  border-radius: 8px;
  background: var(--surface-muted);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 2px;
}

.res-k {
  font-size: 11px;
  color: var(--text-tertiary);
}

.res-v {
  font-size: 13px;
  font-weight: 700;
  font-variant-numeric: tabular-nums;
}

.res-v.good {
  color: #16a34a;
}

.offset-summary {
  margin-top: 10px;
  padding: 6px 10px;
  border-radius: 8px;
  background: #eff6ff;
  border: 1px solid rgba(22, 119, 255, 0.16);
  font-size: 12px;
  color: #1d4ed8;
  font-variant-numeric: tabular-nums;
}

.import-hint {
  margin-top: 10px;
  padding: 8px 10px;
  border-radius: 8px;
  background: #f8fafc;
  border: 1px dashed rgba(15, 23, 42, 0.14);
  font-size: 12px;
  color: var(--text-secondary);
  line-height: 1.45;
}

.points-digest {
  margin-top: 12px;
  padding: 10px;
  border-radius: 10px;
  background: var(--surface-muted);
  border: 1px solid var(--border);
  display: flex;
  flex-direction: column;
  gap: 5px;
}

.digest-title {
  font-size: 11.5px;
  font-weight: 600;
  color: var(--text-secondary);
  margin-bottom: 2px;
}

.digest-row {
  display: grid;
  grid-template-columns: 44px 72px minmax(0, 1fr);
  align-items: center;
  gap: 6px;
  font-size: 11.5px;
  font-variant-numeric: tabular-nums;
}

.digest-id {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  font-weight: 600;
  color: var(--text);
}

.digest-uv {
  color: var(--text-secondary);
}

.digest-xy {
  color: var(--text-tertiary);
  text-align: right;
  white-space: nowrap;
  overflow: hidden;
  text-overflow: ellipsis;
}

.wizard-footer {
  margin-top: 16px;
  padding-top: 12px;
  border-top: 1px solid var(--border);
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
  flex-wrap: wrap;
}

.wizard-footer.end {
  justify-content: flex-end;
}

@media (max-width: 1080px) {
  .calib-shell-layout {
    grid-template-columns: 1fr;
  }
  .calib-sidebar {
    position: static;
  }
  .calib-layout {
    grid-template-columns: 1fr;
  }
}
</style>
