<template>
  <AppHeader :has-sidebar="true" :connected="connected" :status-text="connected ? '串口已连接' : '未连接'" />
  <div class="mobile-drawer-backdrop" :class="{ 'is-open': mobileSidebarOpen }" @click="closeMobileSidebar" />

  <main class="dataset-workspace">
    <!-- 左侧极简边栏：腕部视野 + 数据集切换 + 质检导出 -->
    <aside class="sidebar-rail mobile-drawer-rail" :class="{ 'is-open': mobileSidebarOpen }">
      <div class="mobile-drawer-head">
        <span class="mobile-drawer-title">数据集</span>
        <button type="button" class="mobile-drawer-close" aria-label="收起侧边栏" @click="closeMobileSidebar">&times;</button>
      </div>
      <div class="rail-vision">
        <CameraPanel :index="1" title="腕部相机" compact />
      </div>

      <div class="rail-divider" />

      <div class="rail-datasets">
        <header class="rail-head">
          <span class="rail-label">数据集</span>
          <div class="rail-head-actions">
            <a-tooltip title="新建数据集">
              <button
                type="button"
                class="rail-icon-btn"
                aria-label="新建数据集"
                @click="openCreateModal"
              >
                <PlusOutlined />
              </button>
            </a-tooltip>
            <a-tooltip title="刷新">
              <button
                type="button"
                class="rail-icon-btn"
                aria-label="刷新列表"
                :disabled="refreshing"
                @click="loadDatasets"
              >
                <ReloadOutlined :spin="refreshing" />
              </button>
            </a-tooltip>
          </div>
        </header>

        <div v-if="datasets.length" class="dataset-list">
          <button
            v-for="ds in datasets"
            :key="ds.slug"
            type="button"
            class="dataset-row"
            :class="{ active: activeSlug === ds.slug }"
            @click="selectDataset(ds.slug)"
          >
            <div class="dataset-row-top">
              <span class="dataset-name">{{ ds.name }}</span>
              <span
                class="dataset-count"
                :class="{ complete: ds.total_episodes >= ds.target_episodes }"
              >
                {{ ds.total_episodes }}/{{ ds.target_episodes }}
              </span>
            </div>
            <div class="dataset-row-sub">
              <span
                v-if="ds.scene_tag"
                class="scene-tag-chip sm"
                :class="sceneTagClass(ds.scene_tag)"
              >
                {{ ds.scene_tag }}
              </span>
              <div class="dataset-task-preview">{{ ds.task }}</div>
            </div>
            <div class="dataset-progress-track">
              <div
                class="dataset-progress-fill"
                :class="{ complete: ds.total_episodes >= ds.target_episodes }"
                :style="{ width: `${Math.min(100, Math.round((ds.total_episodes / Math.max(1, ds.target_episodes)) * 100))}%` }"
              />
            </div>
          </button>
        </div>

        <div v-else-if="datasetsLoaded" class="rail-empty">
          暂无数据集，点击「+」新建
        </div>
      </div>

      <footer v-if="activeDataset" class="rail-footer">
        <button
          type="button"
          class="rail-footer-btn"
          :disabled="validating || isCollecting"
          @click="runValidate"
        >
          <SafetyCertificateOutlined />
          <span>{{ validating ? '校验中...' : '数据质检' }}</span>
        </button>
        <a-dropdown
          v-model:open="exportMenuOpen"
          placement="topRight"
          :trigger="['click']"
          :disabled="activeDataset.total_episodes === 0 || isCollecting"
        >
          <button
            type="button"
            class="rail-footer-btn primary"
            :disabled="activeDataset.total_episodes === 0 || isCollecting"
          >
            <DownloadOutlined />
            <span>导出数据包</span>
            <svg class="export-caret" :class="{ open: exportMenuOpen }" viewBox="0 0 12 12" fill="none" aria-hidden="true">
              <path d="M3 7.2 6 4.2 9 7.2" stroke="currentColor" stroke-width="1.5" stroke-linecap="round" stroke-linejoin="round" />
            </svg>
          </button>
          <template #overlay>
            <div class="so101-export-popover" role="menu">
              <div class="so101-export-title">选择导出格式</div>
              <button type="button" class="so101-export-item" role="menuitem" @click="downloadExport('v3.0')">
                <div class="so101-export-head">
                  <strong>LeRobot v3.0</strong>
                  <span class="so101-export-badge is-new">最新 · 推荐</span>
                </div>
                <span class="so101-export-desc">兼容 lerobot 0.4+，分片合并、解压即训</span>
              </button>
              <button type="button" class="so101-export-item" role="menuitem" @click="downloadExport('v2.1')">
                <div class="so101-export-head">
                  <strong>LeRobot v2.1</strong>
                  <span class="so101-export-badge">经典格式</span>
                </div>
                <span class="so101-export-desc">单条独立文件，兼容旧版 lerobot 0.3</span>
              </button>
            </div>
          </template>
        </a-dropdown>
      </footer>
    </aside>

    <!-- 右侧纯净无卡片数采流水线 -->
    <section class="dataset-canvas">
      <div v-if="activeDataset" class="canvas-inner">
        <!-- 顶部信息栏（精简紧凑布局） -->
        <header class="canvas-header">
          <div class="header-identity">
            <div class="title-line">
              <h1 class="ds-title">{{ activeDataset.name }}</h1>
              <a-dropdown
                v-model:open="sceneTagMenuOpen"
                placement="bottomLeft"
                :trigger="['click']"
                :disabled="isCollecting || sceneTagSaving"
              >
                <button
                  type="button"
                  class="scene-tag-btn"
                  :class="activeDataset.scene_tag ? sceneTagClass(activeDataset.scene_tag) : 'empty'"
                  :disabled="isCollecting || sceneTagSaving"
                  :title="activeDataset.scene_tag ? '点击切换场景标签' : '点击设置场景标签'"
                >
                  <span>{{ sceneTagSaving ? '保存中...' : (activeDataset.scene_tag || '+ 场景标签') }}</span>
                </button>
                <template #overlay>
                  <div class="so101-scene-popover" role="menu">
                    <div class="so101-scene-title">场景标签（单选）</div>
                    <button
                      v-for="tag in SCENE_TAG_OPTIONS"
                      :key="tag"
                      type="button"
                      class="so101-scene-item"
                      :class="{ active: activeDataset.scene_tag === tag }"
                      role="menuitemradio"
                      :aria-checked="activeDataset.scene_tag === tag"
                      @click="quickSetSceneTag(tag)"
                    >
                      <span class="so101-scene-dot" :class="sceneTagClass(tag)" />
                      <span class="so101-scene-label">{{ tag }}</span>
                      <span v-if="activeDataset.scene_tag === tag" class="so101-scene-check">当前</span>
                    </button>
                    <button
                      v-if="activeDataset.scene_tag"
                      type="button"
                      class="so101-scene-item clear"
                      role="menuitem"
                      @click="quickSetSceneTag('')"
                    >
                      <span>清除标签</span>
                    </button>
                  </div>
                </template>
              </a-dropdown>
              <span
                v-if="activeDataset.total_episodes >= activeDataset.target_episodes"
                class="goal-badge"
              >
                已达标
              </span>
              <a-tooltip
                :title="
                  cameraLock.enabled
                    ? '已锁定腕部相机曝光/白平衡，点击前往设置调整'
                    : '未锁定腕部相机曝光/白平衡，光线变化时画面可能明暗波动，点击前往设置锁定'
                "
              >
                <RouterLink
                  to="/settings?tab=camera"
                  class="meta-lock"
                  :class="cameraLock.enabled ? 'ok' : 'warn'"
                >
                  <span class="lock-dot" :class="cameraLock.enabled ? 'ok' : 'warn'" />
                  <span>{{ cameraLock.enabled ? '曝光已锁' : '曝光未锁定' }}</span>
                </RouterLink>
              </a-tooltip>
            </div>
            <div class="task-pill-row">
              <span class="task-tag">指令</span>
              <p class="task-text">{{ activeDataset.task }}</p>
            </div>
          </div>

          <div class="header-actions">
            <input
              ref="globalVideoInput"
              type="file"
              accept="video/mp4,video/quicktime,video/webm,video/x-matroska,video/x-msvideo,video/*"
              style="display: none"
              @change="onGlobalVideoFileChange"
            />
            <button
              v-if="activeDataset.has_global_video"
              type="button"
              class="ghost-btn global-ready"
              :disabled="uploadingGlobalVideo || isCollecting"
              title="查看、替换或删除该数据集的全局视角视频"
              @click="openGlobalVideoModal"
            >
              <span class="global-dot" />
              <VideoCameraOutlined />
              <span>{{ uploadingGlobalVideo ? '上传中...' : '全局视角' }}</span>
            </button>
            <button
              v-else
              type="button"
              class="ghost-btn"
              :disabled="uploadingGlobalVideo || isCollecting"
              title="上传一段全局视角展示视频（不影响 ACT 训练集导出）"
              @click="triggerGlobalVideoUpload"
            >
              <UploadOutlined />
              <span>{{ uploadingGlobalVideo ? '上传中...' : '上传全局视角' }}</span>
            </button>
            <a-tooltip :title="activeDataset.path">
              <button type="button" class="ghost-btn" @click="copyDatasetPath">
                <CopyOutlined />
                <span>{{ activeDataset.path.startsWith('oss://') ? '复制路径' : '复制目录' }}</span>
              </button>
            </a-tooltip>
            <button
              type="button"
              class="ghost-btn"
              :disabled="isCollecting"
              @click="openEditModal"
            >
              <EditOutlined />
              <span>配置</span>
            </button>
            <button
              type="button"
              class="ghost-btn danger"
              :disabled="isCollecting"
              @click="openDeleteDatasetModal"
            >
              <DeleteOutlined />
              <span>删除</span>
            </button>
          </div>
        </header>

        <!-- 核心统计与采集按钮 -->
        <section class="hero-strip">
          <div class="kpi-row">
            <div class="kpi-item">
              <span class="kpi-value">
                {{ activeDataset.total_episodes }}
                <span class="kpi-sub">/ {{ activeDataset.target_episodes }}</span>
              </span>
              <span class="kpi-label">已收录条数</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                <template v-if="rawDurationParts.mins > 0">
                  {{ rawDurationParts.mins }}<span class="kpi-sub kpi-unit">m</span>
                </template>
                {{ rawDurationParts.secs }}<span class="kpi-sub">s</span>
              </span>
              <span class="kpi-label">总原始时长</span>
            </div>
            <div class="kpi-sep" />
            <div class="kpi-item">
              <span class="kpi-value">
                <template v-if="procDurationParts.mins > 0">
                  {{ procDurationParts.mins }}<span class="kpi-sub kpi-unit">m</span>
                </template>
                {{ procDurationParts.secs }}<span class="kpi-sub">s</span>
              </span>
              <span class="kpi-label">总处理后时长</span>
            </div>
          </div>

          <div class="hero-right">
            <a-tooltip :title="!connected && !isCollecting ? '请先在顶栏或主页连接机械臂串口' : ''">
              <button
                v-if="!isCollecting"
                type="button"
                class="cta-btn start"
                :disabled="starting || collector.replaying || !connected"
                @click="startCollectOne"
              >
                <PlayCircleOutlined />
                <span>{{ starting ? '启动中...' : '采集下一条' }}</span>
              </button>
              <button
                v-else
                type="button"
                class="cta-btn stop"
                @click="stopCollect"
              >
                <StopOutlined />
                <span>急停并丢弃</span>
              </button>
            </a-tooltip>
          </div>
        </section>

        <!-- 实时录制 / 门禁反馈 -->
        <section v-if="showStatusStrip" class="status-strip" :class="statusStripClass">
          <div class="status-strip-main">
            <span class="phase-dot" :class="collector.phase" />
            <span class="phase-label">{{ phaseLabel }}</span>
            <span class="status-detail">{{ statusMessage }}</span>
          </div>
          <div class="status-strip-metrics">
            <span v-if="collector.active || collector.frame_count > 0" class="metric-mono">
              {{ collector.frame_count }} 帧 · {{ formatDurationMs(collector.duration_s) }}
            </span>
            <span v-if="collector.active && agentStatus?.step_count" class="metric-mono">
              第 {{ agentStatus.step_count }} 步
            </span>
            <button
              v-if="collector.last_outcome === 'committed' && collector.last_episode && !collector.active"
              type="button"
              class="inline-link-btn"
              @click="openVideoPreview(collector.last_episode.episode_index)"
            >
              回看刚录视频
            </button>
          </div>
        </section>

        <!-- 真机开环回放反馈 -->
        <section
          v-if="collector.replay_info"
          class="status-strip"
          :class="collector.replaying ? 'recording' : (collector.replay_info.status === 'done' ? 'committed' : 'discarded')"
        >
          <div class="status-strip-main">
            <span class="phase-dot" :class="collector.replaying ? 'recording_motion' : 'committed'" />
            <span class="phase-label">{{ collector.replaying ? '开环回放中' : '回放完成' }}</span>
            <span class="status-detail">
              {{ formatEpisodeNo(collector.replay_info.episode_index) }} · {{ collector.replay_info.message }}
            </span>
          </div>
          <button
            v-if="collector.replaying"
            type="button"
            class="inline-link-btn danger"
            @click="stopCollect"
          >
            急停
          </button>
        </section>

        <!-- 质检结果条 -->
        <section
          v-if="validateReport && validateReport.slug === activeDataset.slug"
          class="validate-strip"
          :class="validateReport.ok ? 'ok' : 'fail'"
        >
          <div class="validate-head">
            <span>
              <strong>{{ validateReport.ok ? '质检通过' : '发现异常' }}</strong>
              · 已校验 {{ validateReport.checked_episodes }} 条 / {{ validateReport.checked_frames.toLocaleString() }} 帧
            </span>
            <button type="button" class="inline-link-btn" @click="validateReport = null">关闭</button>
          </div>
          <ul v-if="validateReport.issues.length" class="validate-list error">
            <li v-for="(msg, i) in validateReport.issues" :key="`iss-${i}`">{{ msg }}</li>
          </ul>
          <ul v-if="validateReport.warnings.length" class="validate-list warn">
            <li v-for="(msg, i) in validateReport.warnings" :key="`wrn-${i}`">{{ msg }}</li>
          </ul>
        </section>

        <!-- 轨迹列表 -->
        <section class="episodes-section">
          <header class="episodes-head">
            <div class="episodes-title-group">
              <h2>已收录轨迹</h2>
              <span class="count-chip">{{ activeDataset.episodes.length }}</span>
            </div>
            <span class="episodes-hint">点击编号或回看可连续翻阅</span>
          </header>

          <div v-if="activeDataset.episodes.length" class="episodes-table">
            <div class="ep-row ep-header">
              <span>编号</span>
              <span>原始时长</span>
              <span>处理后时长</span>
              <span>时间</span>
              <span class="ep-col-actions">操作</span>
            </div>

            <div
              v-for="ep in visibleEpisodes"
              :key="ep.episode_index"
              class="ep-row ep-body-row"
            >
              <button
                type="button"
                class="ep-idx-btn"
                title="点击回看处理后视频"
                @click="openVideoPreview(ep.episode_index, 'processed')"
              >
                {{ formatEpisodeNo(ep.episode_index) }}
              </button>
              <span class="ep-mono">
                <strong>{{ formatDurationMs(ep.raw_duration_s ?? ep.duration_s) }}</strong>
              </span>
              <span class="ep-mono">
                <strong>{{ formatDurationMs(ep.duration_s) }}</strong>
              </span>
              <span class="ep-time" :title="ep.created_at">{{ formatShortTime(ep.created_at) }}</span>
              <span class="ep-actions">
                <button
                  type="button"
                  class="row-action"
                  title="回看未裁剪时长的原始视频"
                  @click="openVideoPreview(ep.episode_index, 'raw')"
                >
                  <VideoCameraOutlined />
                  <span>回看原始</span>
                </button>
                <button
                  type="button"
                  class="row-action"
                  title="回看去除思考停顿的处理后视频"
                  @click="openVideoPreview(ep.episode_index, 'processed')"
                >
                  <VideoCameraOutlined />
                  <span>回看处理</span>
                </button>
                <button
                  type="button"
                  class="row-action danger icon-only"
                  aria-label="删除"
                  title="删除此条"
                  :disabled="isCollecting || collector.replaying"
                  @click="openDeleteEpisodeModal(ep.episode_index)"
                >
                  <DeleteOutlined />
                </button>
              </span>
            </div>

            <div v-if="remainingEpisodeCount > 0" class="episodes-more-bar">
              <button type="button" class="episodes-more-btn" @click="loadMoreEpisodes">
                加载更多（剩余 {{ remainingEpisodeCount }} 条）
              </button>
              <button type="button" class="episodes-more-link" @click="showAllEpisodes">
                展开全部
              </button>
            </div>
          </div>

          <div v-else class="episodes-empty">
            <p class="empty-title">准备就绪，等待采集第一条轨迹</p>
            <p class="empty-desc">
              放好桌面目标后点击右上角「采集下一条」：系统将自动归扫描位、跳过思考停顿以 30Hz 录制运动帧，并仅收录成功且数据完整的轨迹。
            </p>
          </div>
        </section>
      </div>

      <!-- 无数据集空态 -->
      <div v-else-if="datasetsLoaded" class="empty-workspace">
        <h2>ACT 数据采集</h2>
        <p>
          利用智能体自动采集 30Hz 单腕部相机轨迹，自动过滤失败与停顿帧，直接产出标准 LeRobot v2.1 数据集。
        </p>
        <button type="button" class="cta-btn start" @click="openCreateModal">
          <PlusOutlined />
          <span>新建数据集</span>
        </button>
      </div>
    </section>
  </main>

  <!-- 新建 / 编辑数据集弹窗 -->
  <a-modal
    v-model:open="modalOpen"
    :title="modalMode === 'create' ? '新建数据集' : '编辑数据集配置'"
    :confirm-loading="modalSaving"
    ok-text="保存"
    cancel-text="取消"
    @ok="submitModal"
  >
    <a-form layout="vertical" class="ds-modal-form">
      <a-form-item label="数据集名称" required>
        <a-input v-model:value="form.name" placeholder="例如：抓取网球_ACT" />
      </a-form-item>
      <a-form-item label="固定采集指令（同时作为任务标注）" required>
        <a-textarea
          v-model:value="form.task"
          :rows="2"
          placeholder="例如：把小球拿起来"
        />
      </a-form-item>
      <a-form-item label="场景标签（单选）">
        <div class="scene-tag-picker" role="radiogroup" aria-label="场景标签">
          <button
            v-for="tag in SCENE_TAG_OPTIONS"
            :key="tag"
            type="button"
            class="scene-tag-option"
            :class="[sceneTagClass(tag), { selected: form.scene_tag === tag }]"
            role="radio"
            :aria-checked="form.scene_tag === tag"
            @click="toggleFormSceneTag(tag)"
          >
            <span class="scene-option-dot" />
            <span>{{ tag }}</span>
          </button>
        </div>
      </a-form-item>
      <a-form-item label="目标条数">
        <a-input-number v-model:value="form.target_episodes" :min="1" :max="10000" style="width: 100%" />
      </a-form-item>

    </a-form>
  </a-modal>

  <!-- 删除数据集二次确认弹窗 -->
  <a-modal
    v-model:open="deleteDatasetModalOpen"
    title="确认删除数据集"
    :confirm-loading="deleteDatasetLoading"
    ok-text="确认彻底删除"
    cancel-text="取消"
    :ok-button-props="{ danger: true, disabled: !canConfirmDeleteDataset }"
    destroy-on-close
    @ok="confirmRemoveDataset"
  >
    <div v-if="activeDataset" class="delete-confirm-body">
      <div class="delete-confirm-alert">
        即将彻底删除数据集「<strong>{{ activeDataset.name }}</strong>」及其全部
        <strong>{{ activeDataset.total_episodes }}</strong> 条轨迹、原始视频、处理后视频与云端存储文件，删除后不可恢复。
      </div>
      <div class="delete-confirm-field">
        <label class="delete-confirm-label">
          请输入数据集名称 <code>{{ activeDataset.name }}</code> 以确认删除：
        </label>
        <a-input
          v-model:value="deleteDatasetInput"
          :placeholder="activeDataset.name"
          autocomplete="off"
          @press-enter="canConfirmDeleteDataset && confirmRemoveDataset()"
        />
      </div>
    </div>
  </a-modal>

  <!-- 删除单条轨迹二次确认弹窗 -->
  <a-modal
    v-model:open="deleteEpisodeModalOpen"
    title="确认删除该条轨迹"
    :confirm-loading="deleteEpisodeLoading"
    ok-text="确认删除"
    cancel-text="取消"
    :ok-button-props="{ danger: true }"
    destroy-on-close
    @ok="confirmRemoveEpisode"
  >
    <div class="delete-confirm-body">
      <div class="delete-confirm-alert">
        确认删除 <strong>Episode {{ formatEpisodeNo(deleteEpisodeTargetIndex) }}</strong>
        及其原始视频、处理后视频与关节轨迹文件？删除后剩余轨迹编号将自动重排，操作不可恢复。
      </div>
    </div>
  </a-modal>

  <!-- MP4 连续快速回看弹窗 -->
  <a-modal
    v-model:open="videoModalOpen"
    :footer="null"
    width="700px"
    destroy-on-close
  >
    <template #title>
      <div class="video-modal-title">
        <span>Episode {{ formatEpisodeNo(videoPreviewIndex) }}</span>
        <div class="video-track-switch">
          <button
            type="button"
            class="track-pill"
            :class="{ active: videoPreviewTrack === 'raw' }"
            @click="switchVideoTrack('raw')"
          >
            原始视频
          </button>
          <button
            type="button"
            class="track-pill"
            :class="{ active: videoPreviewTrack === 'processed' }"
            @click="switchVideoTrack('processed')"
          >
            处理后视频
          </button>
        </div>
        <span v-if="previewEpisodeMeta" class="video-modal-meta">
          原始 {{ (previewEpisodeMeta.raw_duration_s ?? previewEpisodeMeta.duration_s).toFixed(1) }}s · 处理后 {{ previewEpisodeMeta.duration_s.toFixed(1) }}s
        </span>
      </div>
    </template>

    <div class="video-review-wrap">
      <video
        v-if="videoPreviewUrl"
        :key="videoPreviewUrl"
        :src="videoPreviewUrl"
        controls
        autoplay
        playsinline
        class="review-video"
      />
      <div class="video-review-footer">
        <span class="video-review-tip">检查要点：无人手遮挡、无明显停顿、夹持稳固</span>
        <div class="video-nav-btns">
          <button
            type="button"
            class="nav-step-btn"
            :disabled="!canPrevVideo"
            @click="stepVideo(-1)"
          >
            <LeftOutlined />
            <span>上一条</span>
          </button>
          <button
            type="button"
            class="nav-step-btn"
            :disabled="!canNextVideo"
            @click="stepVideo(1)"
          >
            <span>下一条</span>
            <RightOutlined />
          </button>
        </div>
      </div>
    </div>
  </a-modal>

  <a-modal
    v-model:open="globalVideoModalOpen"
    :footer="null"
    :destroy-on-close="true"
    width="760px"
  >
    <template #title>
      <div class="video-modal-title">
        <span>全局视角视频</span>
        <span v-if="activeDataset" class="video-modal-meta">{{ activeDataset.name }}</span>
      </div>
    </template>
    <div v-if="activeDataset" class="video-review-wrap">
      <video
        :key="globalVideoSrc"
        :src="globalVideoSrc"
        class="review-video"
        controls
        autoplay
        playsinline
      />
      <div class="video-review-footer">
        <span class="video-review-tip">仅用于展示与查看全局视角，不会混入 ACT 训练集</span>
        <div class="video-nav-btns">
          <button
            type="button"
            class="nav-step-btn"
            :disabled="uploadingGlobalVideo"
            @click="triggerGlobalVideoUpload"
          >
            <UploadOutlined />
            <span>{{ uploadingGlobalVideo ? '上传中...' : '重新上传' }}</span>
          </button>
          <button
            type="button"
            class="nav-step-btn danger"
            :disabled="deletingGlobalVideo || uploadingGlobalVideo"
            @click="onDeleteGlobalVideo"
          >
            <DeleteOutlined />
            <span>{{ deletingGlobalVideo ? '删除中...' : '删除' }}</span>
          </button>
        </div>
      </div>
    </div>
  </a-modal>
</template>

<script setup lang="ts">
import { computed, onMounted, reactive, ref } from 'vue'
import {
  App as AntApp,
  Dropdown as ADropdown,
  Form as AForm,
  FormItem as AFormItem,
  Input as AInput,
  InputNumber as AInputNumber,
  Modal as AModal,
  Textarea as ATextarea,
  Tooltip as ATooltip,
} from 'ant-design-vue'
import {
  CopyOutlined,
  DeleteOutlined,
  DownloadOutlined,
  EditOutlined,
  LeftOutlined,
  PlayCircleOutlined,
  PlusOutlined,
  ReloadOutlined,
  RightOutlined,
  SafetyCertificateOutlined,
  StopOutlined,
  UploadOutlined,
  VideoCameraOutlined,
} from '@ant-design/icons-vue'
import { api, errorMessage } from '../api'
import AppHeader from '../components/AppHeader.vue'
import CameraPanel from '../components/CameraPanel.vue'
import { useRobotStatus } from '../composables/useRobotStatus'
import { useMobileSidebar } from '../composables/useMobileSidebar'
import { useSmartPoll } from '../composables/useSmartPoll'
import type {
  AgentRunStatusResponse,
  CameraLockInfo,
  DatasetCollectorStatus,
  DatasetDetail,
  DatasetSceneTag,
  DatasetSummary,
  DatasetValidateReport,
} from '../types'

const SCENE_TAG_OPTIONS: ReadonlyArray<Exclude<DatasetSceneTag, ''>> = ['工业', '农业', '家庭服务']

function sceneTagClass(tag?: string): string {
  if (tag === '工业') return 'is-industrial'
  if (tag === '农业') return 'is-agriculture'
  if (tag === '家庭服务') return 'is-home'
  return ''
}

const { message, modal } = AntApp.useApp()
const { liveConnected: connected, refreshSharedRobotStatus } = useRobotStatus()
const { mobileSidebarOpen, closeMobileSidebar } = useMobileSidebar()

const datasets = ref<DatasetSummary[]>([])
const datasetsLoaded = ref(false)
const refreshing = ref(false)
const activeSlug = ref<string | null>(null)
const activeDataset = ref<DatasetDetail | null>(null)
const EPISODE_PAGE_SIZE = 60
const visibleEpisodeCount = ref(EPISODE_PAGE_SIZE)
const cameraLock = ref<CameraLockInfo>({ enabled: false, lock_awb: true, lock_ae: true, lock_af: true })
const starting = ref(false)
const validating = ref(false)
const validateReport = ref<DatasetValidateReport | null>(null)
const agentStatus = ref<AgentRunStatusResponse | null>(null)

const collector = ref<DatasetCollectorStatus>({
  active: false,
  slug: null,
  session_id: null,
  phase: 'idle',
  detail: '',
  frame_count: 0,
  fps: 30,
  duration_s: 0,
  last_outcome: '',
  last_reason: '',
  last_episode: null,
  replaying: false,
  replay_info: null,
})

const modalOpen = ref(false)
const modalMode = ref<'create' | 'edit'>('create')
const modalSaving = ref(false)
const sceneTagMenuOpen = ref(false)
const sceneTagSaving = ref(false)
const form = reactive({
  name: '',
  task: '',
  scene_tag: '' as DatasetSceneTag,
  target_episodes: 50,
  auto_return_scan: true,
})

function toggleFormSceneTag(tag: Exclude<DatasetSceneTag, ''>) {
  form.scene_tag = form.scene_tag === tag ? '' : tag
}

async function quickSetSceneTag(tag: DatasetSceneTag) {
  const ds = activeDataset.value
  if (!ds || sceneTagSaving.value || isCollecting.value) return
  sceneTagMenuOpen.value = false
  if ((ds.scene_tag || '') === tag) return
  sceneTagSaving.value = true
  try {
    const res = await api<{ ok: boolean; dataset: DatasetDetail }>(
      `/api/datasets/${encodeURIComponent(ds.slug)}`,
      'PATCH',
      { scene_tag: tag },
    )
    if (res?.dataset) {
      if (activeDataset.value?.slug === res.dataset.slug) {
        activeDataset.value = res.dataset
      }
      datasets.value = datasets.value.map((item) =>
        item.slug === res.dataset.slug ? { ...item, scene_tag: res.dataset.scene_tag } : item,
      )
    }
    message.success(tag ? `已设置场景标签「${tag}」` : '已清除场景标签')
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    sceneTagSaving.value = false
  }
}

const deleteDatasetModalOpen = ref(false)
const deleteDatasetLoading = ref(false)
const deleteDatasetInput = ref('')

const deleteEpisodeModalOpen = ref(false)
const deleteEpisodeLoading = ref(false)
const deleteEpisodeTargetIndex = ref(0)

const videoModalOpen = ref(false)
const videoPreviewIndex = ref(0)
const videoPreviewTrack = ref<'raw' | 'processed'>('processed')
const videoPreviewUrl = ref('')

let prevCollectorActive = false
let prevReplaying = false

const isCollecting = computed(() => Boolean(collector.value.active))
const canConfirmDeleteDataset = computed(() => {
  if (!activeDataset.value) return false
  return deleteDatasetInput.value.trim() === activeDataset.value.name.trim()
})

const reversedEpisodes = computed(() => {
  const eps = activeDataset.value?.episodes || []
  return [...eps].reverse()
})

const visibleEpisodes = computed(() => reversedEpisodes.value.slice(0, visibleEpisodeCount.value))

const remainingEpisodeCount = computed(() =>
  Math.max(0, reversedEpisodes.value.length - visibleEpisodeCount.value)
)

function loadMoreEpisodes() {
  visibleEpisodeCount.value += EPISODE_PAGE_SIZE
}

function showAllEpisodes() {
  visibleEpisodeCount.value = reversedEpisodes.value.length
}

const previewEpisodeMeta = computed(() => {
  return activeDataset.value?.episodes.find((e) => e.episode_index === videoPreviewIndex.value) || null
})

const canPrevVideo = computed(() => {
  const eps = activeDataset.value?.episodes || []
  return eps.some((e) => e.episode_index === videoPreviewIndex.value - 1)
})

const canNextVideo = computed(() => {
  const eps = activeDataset.value?.episodes || []
  return eps.some((e) => e.episode_index === videoPreviewIndex.value + 1)
})

const showStatusStrip = computed(() => {
  if (collector.value.active) return true
  if (collector.value.slug && collector.value.slug === activeSlug.value && collector.value.last_outcome) return true
  return false
})

const statusStripClass = computed(() => {
  const p = collector.value.phase
  if (p === 'recording_motion' || p === 'preparing_scan' || p === 'waiting_vlm' || p === 'saving' || p === 'returning_scan') {
    return 'recording'
  }
  if (p === 'committed') return 'committed'
  if (p === 'discarded' || p === 'error') return 'discarded'
  return ''
})

const phaseLabel = computed(() => {
  const map: Record<string, string> = {
    idle: '待机',
    preparing_scan: '归扫描位',
    waiting_vlm: '规划中 · 暂停录帧',
    recording_motion: '30Hz 录制中',
    saving: '保存入库',
    returning_scan: '回扫描位',
    committed: '已收录',
    discarded: '已丢弃',
    error: '异常',
  }
  return map[collector.value.phase] || collector.value.phase
})

const statusMessage = computed(() => {
  if (collector.value.active) {
    return collector.value.detail || '智能体执行中...'
  }
  return collector.value.last_reason || collector.value.detail || ''
})

function splitDurationMs(totalSeconds: number): { mins: number; secs: string } {
  const safe = Number.isFinite(totalSeconds) && totalSeconds > 0 ? totalSeconds : 0
  const rounded = Math.round(safe * 10) / 10
  const mins = Math.floor(rounded / 60)
  const rem = Math.round((rounded - mins * 60) * 10) / 10
  return { mins, secs: rem.toFixed(1) }
}

function formatDurationMs(totalSeconds: number): string {
  const { mins, secs } = splitDurationMs(totalSeconds)
  return mins > 0 ? `${mins}m ${secs}s` : `${secs}s`
}

const rawDurationParts = computed(() =>
  splitDurationMs(activeDataset.value?.total_raw_duration_s ?? activeDataset.value?.total_duration_s ?? 0)
)

const procDurationParts = computed(() =>
  splitDurationMs(activeDataset.value?.total_duration_s ?? 0)
)

function formatShortTime(ts: string): string {
  if (!ts) return '—'
  // "2026-12-01 15:28:33" -> "12-01 15:28"
  const m = ts.match(/\d{4}-(\d{2}-\d{2})\s+(\d{2}:\d{2})/)
  return m ? `${m[1]} ${m[2]}` : ts
}

async function copyDatasetPath() {
  if (!activeDataset.value?.path) return
  try {
    await navigator.clipboard.writeText(activeDataset.value.path)
    message.success('已复制数据集目录路径')
  } catch {
    message.info(activeDataset.value.path)
  }
}

async function loadDatasets() {
  if (refreshing.value) return
  refreshing.value = true
  try {
    const qs = new URLSearchParams({ include_detail: '1' })
    if (activeSlug.value) qs.set('active_slug', activeSlug.value)
    const res = await api<{
      ok: boolean
      datasets: DatasetSummary[]
      active_dataset?: DatasetDetail | null
      collector: DatasetCollectorStatus
      camera_lock: CameraLockInfo
    }>(`/api/datasets?${qs.toString()}`)
    datasets.value = res.datasets || []
    collector.value = res.collector
    if (res.camera_lock) cameraLock.value = res.camera_lock

    if (res.active_dataset !== undefined) {
      if (res.active_dataset) {
        const switched = activeSlug.value !== res.active_dataset.slug
        activeSlug.value = res.active_dataset.slug
        activeDataset.value = res.active_dataset
        if (switched) visibleEpisodeCount.value = EPISODE_PAGE_SIZE
      } else {
        activeSlug.value = null
        activeDataset.value = null
      }
    } else if (activeSlug.value && datasets.value.some((d) => d.slug === activeSlug.value)) {
      await loadDatasetDetail(activeSlug.value)
    } else if (datasets.value.length > 0) {
      await selectDataset(datasets.value[0].slug)
    } else {
      activeSlug.value = null
      activeDataset.value = null
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    refreshing.value = false
    datasetsLoaded.value = true
  }
}

async function loadDatasetDetail(slug: string) {
  try {
    const res = await api<{ ok: boolean; dataset: DatasetDetail; camera_lock: CameraLockInfo }>(
      `/api/datasets/${encodeURIComponent(slug)}`
    )
    activeDataset.value = res.dataset
    if (res.camera_lock) cameraLock.value = res.camera_lock
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function selectDataset(slug: string) {
  closeMobileSidebar()
  if (activeSlug.value !== slug) {
    visibleEpisodeCount.value = EPISODE_PAGE_SIZE
  }
  activeSlug.value = slug
  validateReport.value = null
  await loadDatasetDetail(slug)
}

function openCreateModal() {
  modalMode.value = 'create'
  form.name = ''
  form.task = ''
  form.scene_tag = ''
  form.target_episodes = 50
  form.auto_return_scan = true
  modalOpen.value = true
}

function openEditModal() {
  if (!activeDataset.value) return
  modalMode.value = 'edit'
  form.name = activeDataset.value.name
  form.task = activeDataset.value.task
  form.scene_tag = (activeDataset.value.scene_tag || '') as DatasetSceneTag
  form.target_episodes = activeDataset.value.target_episodes
  form.auto_return_scan = true
  modalOpen.value = true
}

async function submitModal() {
  if (!form.name.trim() || !form.task.trim()) {
    message.warning('请填写数据集名称与固定采集指令')
    return
  }
  modalSaving.value = true
  try {
    if (modalMode.value === 'create') {
      const res = await api<{ ok: boolean; dataset: DatasetDetail }>('/api/datasets', 'POST', {
        name: form.name.trim(),
        task: form.task.trim(),
        scene_tag: form.scene_tag,
        target_episodes: form.target_episodes,
        auto_return_scan: form.auto_return_scan,
      })
      modalOpen.value = false
      message.success(`已创建数据集「${res.dataset.name}」`)
      activeSlug.value = res.dataset.slug
      await loadDatasets()
    } else if (activeSlug.value) {
      const res = await api<{ ok: boolean; dataset: DatasetDetail }>(
        `/api/datasets/${encodeURIComponent(activeSlug.value)}`,
        'PATCH',
        {
          name: form.name.trim(),
          task: form.task.trim(),
          scene_tag: form.scene_tag,
          target_episodes: form.target_episodes,
          auto_return_scan: form.auto_return_scan,
        }
      )
      activeDataset.value = res.dataset
      modalOpen.value = false
      message.success('配置已更新')
      await loadDatasets()
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    modalSaving.value = false
  }
}

function openDeleteDatasetModal() {
  if (!activeDataset.value || isCollecting.value) return
  deleteDatasetInput.value = ''
  deleteDatasetModalOpen.value = true
}

async function confirmRemoveDataset() {
  if (!activeSlug.value || !canConfirmDeleteDataset.value) return
  deleteDatasetLoading.value = true
  try {
    await api(`/api/datasets/${encodeURIComponent(activeSlug.value)}`, 'DELETE')
    deleteDatasetModalOpen.value = false
    deleteDatasetInput.value = ''
    message.success('数据集已彻底删除')
    activeSlug.value = null
    activeDataset.value = null
    validateReport.value = null
    await loadDatasets()
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    deleteDatasetLoading.value = false
  }
}

async function startCollectOne() {
  if (!activeSlug.value) return
  starting.value = true
  validateReport.value = null
  try {
    await api(`/api/datasets/${encodeURIComponent(activeSlug.value)}/collect/start`, 'POST', {
      dry_run: false,
      max_motion_s: 45,
    })
    prevCollectorActive = true
    await pollCollectStatus()
    collectPoller.kick(false)
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    starting.value = false
  }
}

async function stopCollect() {
  try {
    await api('/api/datasets/collect/stop', 'POST')
    message.warning('已下发急停中断信号')
    collectPoller.kick(true)
  } catch (err) {
    message.error(errorMessage(err))
  }
}

async function pollCollectStatus() {
  try {
    const res = await api<{
      ok: boolean
      collector: DatasetCollectorStatus
      agent: AgentRunStatusResponse
      camera_lock: CameraLockInfo
    }>('/api/datasets/collect/status')
    collector.value = res.collector
    agentStatus.value = res.agent
    if (res.camera_lock) cameraLock.value = res.camera_lock

    if (prevCollectorActive && !res.collector.active) {
      if (res.collector.last_outcome === 'committed') {
        message.success(res.collector.last_reason || '新轨迹已收录')
      } else if (res.collector.last_outcome === 'discarded') {
        message.warning(res.collector.last_reason || '未达标，已自动丢弃')
      }
      await loadDatasets()
    }
    if (prevReplaying && !res.collector.replaying && res.collector.replay_info) {
      if (res.collector.replay_info.status === 'done') {
        message.success(res.collector.replay_info.message)
      } else {
        message.warning(res.collector.replay_info.message)
      }
    }
    prevCollectorActive = Boolean(res.collector.active)
    prevReplaying = Boolean(res.collector.replaying)
  } catch {
    // 忽略短暂轮询抖动
  }
}

function openVideoPreview(episodeIndex: number, track: 'raw' | 'processed' = 'processed') {
  if (!activeSlug.value) return
  videoPreviewIndex.value = episodeIndex
  videoPreviewTrack.value = track
  videoPreviewUrl.value = `/api/datasets/${encodeURIComponent(activeSlug.value)}/episodes/${episodeIndex}/video?track=${track}&t=${Date.now()}`
  videoModalOpen.value = true
}

function switchVideoTrack(track: 'raw' | 'processed') {
  if (videoPreviewTrack.value === track) return
  openVideoPreview(videoPreviewIndex.value, track)
}

function stepVideo(delta: number) {
  const next = videoPreviewIndex.value + delta
  if (activeDataset.value?.episodes.some((e) => e.episode_index === next)) {
    openVideoPreview(next, videoPreviewTrack.value)
  }
}

function formatEpisodeNo(episodeIndex: number): string {
  return `#${String(episodeIndex + 1).padStart(3, '0')}`
}

function openDeleteEpisodeModal(episodeIndex: number) {
  if (!activeSlug.value || isCollecting.value) return
  deleteEpisodeTargetIndex.value = episodeIndex
  deleteEpisodeModalOpen.value = true
}

async function confirmRemoveEpisode() {
  if (!activeSlug.value) return
  const episodeIndex = deleteEpisodeTargetIndex.value
  deleteEpisodeLoading.value = true
  try {
    const res = await api<{ ok: boolean; dataset: DatasetDetail }>(
      `/api/datasets/${encodeURIComponent(activeSlug.value)}/episodes/${episodeIndex}`,
      'DELETE'
    )
    deleteEpisodeModalOpen.value = false
    activeDataset.value = res.dataset
    message.success(`已删除 ${formatEpisodeNo(episodeIndex)} 并完成重排`)
    await loadDatasets()
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    deleteEpisodeLoading.value = false
  }
}

async function runValidate() {
  if (!activeSlug.value) return
  validating.value = true
  try {
    const report = await api<DatasetValidateReport>(
      `/api/datasets/${encodeURIComponent(activeSlug.value)}/validate`,
      'POST'
    )
    validateReport.value = report
    if (report.ok) {
      message.success(`质检通过：${report.checked_episodes} 条 / ${report.checked_frames.toLocaleString()} 帧`)
    } else {
      message.error(`质检发现 ${report.issues.length} 个问题`)
    }
  } catch (err) {
    message.error(errorMessage(err))
  } finally {
    validating.value = false
  }
}

const exportMenuOpen = ref(false)

function downloadExport(version: 'v2.1' | 'v3.0' = 'v3.0') {
  if (!activeSlug.value) return
  exportMenuOpen.value = false
  const url = `/api/datasets/${encodeURIComponent(activeSlug.value)}/export?version=${encodeURIComponent(version)}`
  const a = document.createElement('a')
  a.href = url
  a.download = `${activeSlug.value}_lerobot_${version}.tar.gz`
  document.body.appendChild(a)
  a.click()
  a.remove()
  message.success(`正在打包下载 LeRobot ${version} 数据包`)
}

const collectPoller = useSmartPoll(pollCollectStatus, {
  getIntervalMs: () => (collector.value.active || collector.value.replaying || starting.value ? 700 : 2500),
})

const globalVideoInput = ref<HTMLInputElement | null>(null)
const uploadingGlobalVideo = ref(false)
const deletingGlobalVideo = ref(false)
const globalVideoModalOpen = ref(false)
const globalVideoRev = ref(0)

const globalVideoSrc = computed(() => {
  if (!activeDataset.value?.has_global_video) return ''
  const base = activeDataset.value.global_video_url || `/api/datasets/${activeDataset.value.slug}/global-video`
  return `${base}?v=${globalVideoRev.value}`
})

function triggerGlobalVideoUpload(): void {
  if (!activeDataset.value || uploadingGlobalVideo.value) return
  if (globalVideoInput.value) {
    globalVideoInput.value.value = ''
    globalVideoInput.value.click()
  }
}

function openGlobalVideoModal(): void {
  if (!activeDataset.value?.has_global_video) return
  globalVideoRev.value = Date.now()
  globalVideoModalOpen.value = true
}

async function onGlobalVideoFileChange(event: Event): Promise<void> {
  const input = event.target as HTMLInputElement
  const file = input.files?.[0]
  const ds = activeDataset.value
  if (!file || !ds) return
  if (file.size > 500 * 1024 * 1024) {
    message.error('全局视角视频不能超过 500 MB')
    return
  }
  uploadingGlobalVideo.value = true
  const hide = message.loading('正在上传并转码全局视角视频，请稍候...', 0)
  try {
    const fd = new FormData()
    fd.append('file', file)
    const resp = await fetch(`/api/datasets/${encodeURIComponent(ds.slug)}/global-video`, {
      method: 'POST',
      body: fd,
      credentials: 'same-origin',
    })
    const payload = await resp.json().catch(() => ({}))
    if (!resp.ok) {
      if (resp.status === 401) {
        throw new Error('登录状态已过期，请刷新页面重新登录后再试')
      }
      throw new Error(payload?.detail || payload?.error || `HTTP ${resp.status}`)
    }
    if (payload?.dataset) {
      if (activeDataset.value?.slug === payload.dataset.slug) {
        activeDataset.value = payload.dataset
      }
      datasets.value = datasets.value.map((item) =>
        item.slug === payload.dataset.slug ? { ...item, ...payload.dataset } : item,
      )
    } else {
      await loadDatasets()
    }
    globalVideoRev.value = Date.now()
    message.success('全局视角视频上传成功')
  } catch (err) {
    message.error(`上传失败：${errorMessage(err)}`)
  } finally {
    hide()
    uploadingGlobalVideo.value = false
    input.value = ''
  }
}

function onDeleteGlobalVideo(): void {
  const ds = activeDataset.value
  if (!ds || !ds.has_global_video) return
  modal.confirm({
    title: '删除全局视角视频',
    content: `确定删除「${ds.name}」的全局视角视频吗？删除后展示页将无法播放。`,
    okText: '确认删除',
    okType: 'danger',
    cancelText: '取消',
    centered: true,
    async onOk() {
      deletingGlobalVideo.value = true
      try {
        const res = await api<{ ok: boolean; dataset?: DatasetDetail }>(
          `/api/datasets/${encodeURIComponent(ds.slug)}/global-video`,
          'DELETE',
        )
        if (res?.dataset) {
          if (activeDataset.value?.slug === res.dataset.slug) {
            activeDataset.value = res.dataset
          }
          datasets.value = datasets.value.map((item) =>
            item.slug === res.dataset!.slug ? { ...item, ...res.dataset! } : item,
          )
        } else {
          await loadDatasets()
        }
        globalVideoModalOpen.value = false
        message.success('已删除全局视角视频')
      } catch (err) {
        message.error(`删除失败：${errorMessage(err)}`)
      } finally {
        deletingGlobalVideo.value = false
      }
    },
  })
}

onMounted(async () => {
  await Promise.all([refreshSharedRobotStatus(false), loadDatasets()])
  prevCollectorActive = Boolean(collector.value.active)
  prevReplaying = Boolean(collector.value.replaying)
  collectPoller.start(false)
})
</script>

<style scoped>
.dataset-workspace {
  display: grid;
  grid-template-columns: var(--sidebar-rail-width, 288px) minmax(0, 1fr);
  height: calc(100vh - var(--header-height, 58px));
  overflow: hidden;
  background: var(--bg, #ffffff);
}

/* 左侧边栏 */
.sidebar-rail {
  display: flex;
  flex-direction: column;
  min-height: 0;
  border-right: 1px solid var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  background: var(--sidebar-rail-bg, #f8f9fb);
  overflow: hidden;
}

.rail-vision {
  padding: 14px 16px 12px;
  flex-shrink: 0;
}

.rail-divider {
  height: 1px;
  background: var(--sidebar-rail-border, rgba(15, 23, 42, 0.065));
  margin: 0 16px;
  flex-shrink: 0;
}

.rail-datasets {
  flex: 1;
  min-height: 0;
  display: flex;
  flex-direction: column;
  padding: 12px 10px 8px;
  overflow: hidden;
}

.rail-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  padding: 0 6px 8px;
}

.rail-label {
  font-size: 12px;
  font-weight: 600;
  color: #64748b;
  letter-spacing: 0.02em;
}

.rail-head-actions {
  display: flex;
  gap: 2px;
}

.rail-icon-btn {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  width: 26px;
  height: 26px;
  border: none;
  border-radius: 6px;
  background: transparent;
  color: var(--text-muted, #64748b);
  cursor: pointer;
  transition: background 0.15s, color 0.15s;
}

.rail-icon-btn:hover {
  background: rgba(15, 23, 42, 0.06);
  color: #0f172a;
}

.dataset-list {
  flex: 1;
  overflow-y: auto;
  display: flex;
  flex-direction: column;
  gap: 4px;
}

.dataset-row {
  text-align: left;
  width: 100%;
  padding: 10px 11px;
  border: 1px solid transparent;
  border-radius: 9px;
  background: transparent;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s, box-shadow 0.15s;
}

.dataset-row:hover {
  background: rgba(15, 23, 42, 0.035);
}

.dataset-row.active {
  background: #ffffff;
  border-color: rgba(15, 23, 42, 0.1);
  box-shadow: 0 1px 3px rgba(15, 23, 42, 0.05);
}

.dataset-row-top {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.dataset-name {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.dataset-count {
  font-size: 11px;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
  color: #64748b;
  flex-shrink: 0;
}

.dataset-count.complete {
  color: #059669;
}

.dataset-row-sub {
  margin-top: 4px;
  display: flex;
  align-items: center;
  gap: 6px;
  min-width: 0;
}

.dataset-task-preview {
  font-size: 12px;
  color: #64748b;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
  min-width: 0;
  flex: 1;
}

.scene-tag-chip {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 20px;
  padding: 0 7px 0 6px;
  flex-shrink: 0;
  border-radius: 6px;
  font-size: 11px;
  font-weight: 500;
  line-height: 1;
  letter-spacing: 0.01em;
  border: 1px solid rgba(15, 23, 42, 0.1);
  background: #f8fafc;
  color: #334155;
  font-variant-numeric: tabular-nums;
}

.scene-tag-chip::before {
  content: "";
  width: 5px;
  height: 5px;
  border-radius: 50%;
  flex-shrink: 0;
}

.scene-tag-chip.sm {
  height: 18px;
  padding: 0 6px 0 5px;
  gap: 4px;
  font-size: 10.5px;
}

.scene-tag-chip.is-industrial {
  color: #1e3a5f;
  background: rgba(59, 130, 246, 0.065);
  border-color: rgba(59, 130, 246, 0.19);
}
.scene-tag-chip.is-industrial::before {
  background: #3b82f6;
}

.scene-tag-chip.is-agriculture {
  color: #14532d;
  background: rgba(16, 185, 129, 0.065);
  border-color: rgba(16, 185, 129, 0.19);
}
.scene-tag-chip.is-agriculture::before {
  background: #10b981;
}

.scene-tag-chip.is-home {
  color: #4c1d95;
  background: rgba(139, 92, 246, 0.07);
  border-color: rgba(139, 92, 246, 0.2);
}
.scene-tag-chip.is-home::before {
  background: #8b5cf6;
}

.scene-tag-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  height: 22px;
  padding: 0 8px 0 7px;
  border-radius: 6px;
  font-size: 11.5px;
  font-weight: 500;
  letter-spacing: 0.01em;
  border: 1px solid rgba(15, 23, 42, 0.1);
  background: #f8fafc;
  color: #334155;
  cursor: pointer;
  white-space: nowrap;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease;
}

.scene-tag-btn::before {
  content: "";
  width: 5.5px;
  height: 5.5px;
  border-radius: 50%;
  flex-shrink: 0;
  background: currentColor;
  opacity: 0.7;
}

.scene-tag-btn:hover:not(:disabled) {
  border-color: rgba(15, 23, 42, 0.2);
  background: rgba(15, 23, 42, 0.03);
}

.scene-tag-btn:disabled {
  opacity: 0.55;
  cursor: not-allowed;
}

.scene-tag-btn.empty {
  background: transparent;
  color: #64748b;
  border: 1px dashed rgba(15, 23, 42, 0.2);
  font-weight: 500;
}

.scene-tag-btn.empty::before {
  display: none;
}

.scene-tag-btn.empty:hover:not(:disabled) {
  color: #0f172a;
  border-color: rgba(15, 23, 42, 0.36);
  background: rgba(15, 23, 42, 0.03);
}

.scene-tag-btn.is-industrial {
  color: #1e3a5f;
  background: rgba(59, 130, 246, 0.065);
  border-color: rgba(59, 130, 246, 0.19);
}
.scene-tag-btn.is-industrial::before {
  background: #3b82f6;
  opacity: 1;
}

.scene-tag-btn.is-agriculture {
  color: #14532d;
  background: rgba(16, 185, 129, 0.065);
  border-color: rgba(16, 185, 129, 0.19);
}
.scene-tag-btn.is-agriculture::before {
  background: #10b981;
  opacity: 1;
}

.scene-tag-btn.is-home {
  color: #4c1d95;
  background: rgba(139, 92, 246, 0.07);
  border-color: rgba(139, 92, 246, 0.2);
}
.scene-tag-btn.is-home::before {
  background: #8b5cf6;
  opacity: 1;
}

.scene-tag-picker {
  display: grid;
  grid-template-columns: repeat(3, minmax(0, 1fr));
  gap: 8px;
}

.scene-tag-option {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 7px;
  height: 36px;
  padding: 0 12px;
  border-radius: 8px;
  border: 1px solid #e2e8f0;
  background: #ffffff;
  color: #334155;
  font-size: 13px;
  font-weight: 500;
  cursor: pointer;
  transition: background-color 0.15s ease, border-color 0.15s ease, color 0.15s ease, box-shadow 0.15s ease;
}

.scene-tag-option:hover {
  background: #f8fafc;
  border-color: #cbd5e1;
}

.scene-option-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  background: #cbd5e1;
  transition: background-color 0.15s ease;
}

.scene-tag-option.is-industrial .scene-option-dot {
  background: #3b82f6;
}

.scene-tag-option.is-agriculture .scene-option-dot {
  background: #10b981;
}

.scene-tag-option.is-home .scene-option-dot {
  background: #8b5cf6;
}

.scene-tag-option.selected.is-industrial {
  background: rgba(59, 130, 246, 0.065);
  border-color: rgba(59, 130, 246, 0.32);
  color: #1e3a5f;
  font-weight: 600;
}

.scene-tag-option.selected.is-agriculture {
  background: rgba(16, 185, 129, 0.065);
  border-color: rgba(16, 185, 129, 0.32);
  color: #14532d;
  font-weight: 600;
}

.scene-tag-option.selected.is-home {
  background: rgba(139, 92, 246, 0.07);
  border-color: rgba(139, 92, 246, 0.32);
  color: #4c1d95;
  font-weight: 600;
}

.dataset-progress-track {
  margin-top: 8px;
  height: 3px;
  border-radius: 99px;
  background: rgba(15, 23, 42, 0.08);
  overflow: hidden;
}

.dataset-progress-fill {
  height: 100%;
  border-radius: 99px;
  background: #0f172a;
  transition: width 0.25s ease;
}

.dataset-progress-fill.complete {
  background: #10b981;
}

.rail-empty {
  padding: 28px 10px;
  text-align: center;
  font-size: 12px;
  color: #94a3b8;
}

.rail-footer {
  padding: 10px 12px 12px;
  border-top: 1px solid var(--border, #e5e7eb);
  display: grid;
  grid-template-columns: 1fr 1fr;
  gap: 8px;
}

.rail-footer-btn {
  width: 100%;
  display: inline-flex;
  align-items: center;
  justify-content: center;
  gap: 5px;
  height: 34px;
  border-radius: 8px;
  border: 1px solid rgba(15, 23, 42, 0.12);
  background: #ffffff;
  color: #0f172a;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s;
}

.export-caret {
  width: 11px;
  height: 11px;
  opacity: 0.78;
  transition: transform 0.16s ease;
}

.export-caret.open {
  transform: rotate(180deg);
}

.rail-footer-btn:hover:not(:disabled) {
  background: #f1f5f9;
}

.rail-footer-btn.primary {
  background: #0f172a;
  border-color: #0f172a;
  color: #ffffff;
}

.rail-footer-btn.primary:hover:not(:disabled) {
  background: #1e293b;
}

.rail-footer-btn:disabled {
  opacity: 0.45;
  cursor: not-allowed;
}

/* 右侧居中画布（与策略页统一 960px 版心） */
.dataset-canvas {
  min-width: 0;
  height: 100%;
  overflow-y: auto;
  padding: 0 36px 40px;
}

.canvas-inner {
  max-width: 960px;
  width: 100%;
  margin: 0 auto;
  display: flex;
  flex-direction: column;
}

.canvas-header {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 16px;
  padding: 24px 0 18px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.07);
}

.header-identity {
  display: flex;
  flex-direction: column;
  gap: 5px;
  min-width: 0;
}

.title-line {
  display: flex;
  align-items: center;
  gap: 8px;
}

.ds-title {
  margin: 0;
  font-size: 21px;
  font-weight: 650;
  letter-spacing: -0.02em;
  color: #0f172a;
}

.goal-badge {
  display: inline-flex;
  align-items: center;
  padding: 2px 8px;
  border-radius: 6px;
  font-size: 11px;
  font-weight: 600;
  background: #ecfdf5;
  color: #059669;
}

.meta-line {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 6px;
  font-size: 12.5px;
  color: #64748b;
}

.meta-sep {
  color: #cbd5e1;
}

.meta-lock {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  text-decoration: none;
  font-weight: 500;
}

.meta-lock.warn {
  color: #b45309;
}

.meta-lock.warn:hover {
  text-decoration: underline;
}

.meta-lock.ok {
  color: #059669;
}

.meta-lock.ok:hover {
  text-decoration: underline;
}

.lock-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
}

.lock-dot.warn {
  background: #d97706;
}

.lock-dot.ok {
  background: #10b981;
}

.header-actions {
  display: flex;
  align-items: center;
  gap: 8px;
  flex-shrink: 0;
}

.ghost-btn {
  display: inline-flex;
  align-items: center;
  gap: 6px;
  height: 32px;
  padding: 0 12px;
  border: 1px solid rgba(15, 23, 42, 0.1);
  border-radius: 8px;
  background: #ffffff;
  color: #334155;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s, color 0.15s, transform 0.12s;
}

.ghost-btn:hover:not(:disabled) {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.22);
  color: #0f172a;
}

.global-dot {
  width: 6px;
  height: 6px;
  border-radius: 50%;
  background: #10b981;
  flex-shrink: 0;
}

.nav-step-btn.danger {
  color: #dc2626;
  border-color: rgba(220, 38, 38, 0.25);
}

.nav-step-btn.danger:hover:not(:disabled) {
  background: #fef2f2;
  border-color: rgba(220, 38, 38, 0.4);
}

.ghost-btn.danger:hover:not(:disabled) {
  background: #fef2f2;
  border-color: rgba(220, 38, 38, 0.3);
  color: #dc2626;
}

.ghost-btn:not(:disabled):active {
  transform: scale(0.97);
}

.ghost-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
}

/* 核心采集与指标带 */
.hero-strip {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 24px;
  padding: 24px 0 22px;
}

.hero-left {
  display: flex;
  flex-direction: column;
  gap: 16px;
  min-width: 0;
  flex: 1;
}

.task-pill-row {
  display: flex;
  align-items: center;
  gap: 10px;
}

.task-tag {
  flex-shrink: 0;
  font-size: 11px;
  font-weight: 600;
  color: #475569;
  background: #f1f5f9;
  padding: 2px 8px;
  border-radius: 6px;
}

.task-text {
  margin: 0;
  font-size: 15.5px;
  font-weight: 550;
  color: #0f172a;
  line-height: 1.45;
}

.kpi-row {
  display: flex;
  align-items: center;
  gap: 26px;
}

.kpi-item {
  display: flex;
  flex-direction: column;
  gap: 3px;
}

.kpi-value {
  font-size: 22px;
  font-weight: 650;
  color: #0f172a;
  font-variant-numeric: tabular-nums;
  letter-spacing: -0.025em;
  line-height: 1.15;
}

.kpi-sub {
  font-size: 13px;
  font-weight: 500;
  color: #94a3b8;
  margin-left: 2px;
}

.kpi-label {
  font-size: 11.5px;
  color: #64748b;
}

.kpi-sep {
  width: 1px;
  height: 30px;
  background: rgba(15, 23, 42, 0.08);
}

.kpi-unit {
  margin-right: 4px;
}

.hero-right {
  flex-shrink: 0;
}

.cta-btn {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  height: 42px;
  padding: 0 22px;
  border: none;
  border-radius: 10px;
  font-size: 14px;
  font-weight: 600;
  cursor: pointer;
  white-space: nowrap;
  transition: background 0.15s, transform 0.1s, box-shadow 0.15s;
}

.cta-btn.start {
  background: #0f172a;
  color: #ffffff;
  box-shadow: 0 2px 6px rgba(15, 23, 42, 0.16);
}

.cta-btn.start:hover:not(:disabled) {
  background: #1e293b;
  transform: translateY(-1px);
  box-shadow: 0 4px 10px rgba(15, 23, 42, 0.2);
}

.cta-btn.stop {
  background: #dc2626;
  color: #ffffff;
  box-shadow: 0 2px 6px rgba(220, 38, 38, 0.22);
}

.cta-btn.stop:hover {
  background: #b91c1c;
}

.cta-btn:disabled {
  opacity: 0.42;
  cursor: not-allowed;
  box-shadow: none;
  transform: none;
}

/* 轻底面规则控制条（与策略页统一） */
.control-surface {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 16px;
  padding: 12px 16px;
  border-radius: 11px;
  background: #f8fafc;
  border: 1px solid rgba(15, 23, 42, 0.065);
}

.control-hint {
  font-size: 12.5px;
  color: #64748b;
}

.control-toggles {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 20px;
}

.opt-toggle {
  display: inline-flex;
  align-items: center;
  gap: 8px;
  font-size: 12.5px;
  font-weight: 500;
  color: #334155;
  cursor: pointer;
  user-select: none;
}

.path-copy-btn {
  display: inline-flex;
  align-items: center;
  gap: 5px;
  border: 1px solid transparent;
  background: transparent;
  color: #64748b;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  padding: 4px 8px;
  border-radius: 6px;
  transition: color 0.15s, background 0.15s, border-color 0.15s;
}

.path-copy-btn:hover {
  color: #0f172a;
  background: #ffffff;
  border-color: rgba(15, 23, 42, 0.08);
}

/* 状态条 */
.status-strip {
  margin-top: 14px;
  padding: 10px 14px;
  border-radius: 9px;
  border: 1px solid #e5e7eb;
  background: #f8fafc;
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
}

.status-strip.recording {
  background: #f0f7ff;
  border-color: #bfdbfe;
}

.status-strip.committed {
  background: #f0fdf4;
  border-color: #bbf7d0;
}

.status-strip.discarded {
  background: #fffbeb;
  border-color: #fde68a;
}

.status-strip-main {
  display: flex;
  align-items: center;
  gap: 9px;
  min-width: 0;
}

.phase-dot {
  width: 8px;
  height: 8px;
  border-radius: 50%;
  background: #94a3b8;
  flex-shrink: 0;
}

.phase-dot.recording_motion {
  background: #2563eb;
  box-shadow: 0 0 0 3px rgba(37, 99, 235, 0.18);
}

.phase-dot.committed {
  background: #10b981;
}

.phase-dot.discarded,
.phase-dot.error {
  background: #d97706;
}

.phase-label {
  font-size: 12.5px;
  font-weight: 600;
  color: #0f172a;
  flex-shrink: 0;
}

.status-detail {
  font-size: 12.5px;
  color: #475569;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.status-strip-metrics {
  display: flex;
  align-items: center;
  gap: 12px;
  font-size: 12.5px;
  color: #475569;
  flex-shrink: 0;
}

.metric-mono {
  font-variant-numeric: tabular-nums;
}

.inline-link-btn {
  border: none;
  background: transparent;
  padding: 0;
  color: #2563eb;
  font-size: 12.5px;
  font-weight: 500;
  cursor: pointer;
}

.inline-link-btn:hover {
  text-decoration: underline;
}

.inline-link-btn.danger {
  color: #dc2626;
}

/* 质检报告 */
.validate-strip {
  margin-top: 12px;
  padding: 11px 14px;
  border-radius: 9px;
  border: 1px solid #e5e7eb;
  font-size: 12.5px;
}

.validate-strip.ok {
  background: #f0fdf4;
  border-color: #bbf7d0;
  color: #166534;
}

.validate-strip.fail {
  background: #fef2f2;
  border-color: #fecaca;
  color: #991b1b;
}

.validate-head {
  display: flex;
  justify-content: space-between;
  align-items: center;
}

.validate-list {
  margin: 6px 0 0;
  padding-left: 18px;
}

.validate-list.error {
  color: #b91c1c;
}

.validate-list.warn {
  color: #b45309;
}

/* 轨迹列表 */
.episodes-section {
  margin-top: 26px;
  flex: 1;
}

.episodes-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 12px;
  margin-bottom: 10px;
}

.episodes-title-group {
  display: flex;
  align-items: center;
  gap: 8px;
}

.episodes-head h2 {
  margin: 0;
  font-size: 13.5px;
  font-weight: 600;
  color: #0f172a;
}

.count-chip {
  display: inline-flex;
  align-items: center;
  justify-content: center;
  min-width: 22px;
  height: 19px;
  padding: 0 6px;
  border-radius: 99px;
  background: #f1f5f9;
  color: #475569;
  font-size: 11.5px;
  font-weight: 600;
  font-variant-numeric: tabular-nums;
}

.episodes-hint {
  font-size: 12px;
  color: #94a3b8;
}

.episodes-table {
  border: 1px solid rgba(15, 23, 42, 0.08);
  border-radius: 11px;
  overflow: hidden;
  background: #ffffff;
}

.ep-row {
  display: grid;
  grid-template-columns: minmax(76px, 0.8fr) minmax(100px, 1fr) minmax(110px, 1fr) minmax(130px, 1.2fr) minmax(210px, 1.3fr);
  align-items: center;
  gap: 12px;
  padding: 10px 14px;
  border-bottom: 1px solid rgba(15, 23, 42, 0.055);
  font-size: 13px;
}

.ep-row:last-child {
  border-bottom: none;
}

.ep-header {
  position: sticky;
  top: 0;
  z-index: 2;
  background: #fafafa;
  font-size: 11.5px;
  font-weight: 600;
  color: #64748b;
  border-bottom: 1px solid rgba(15, 23, 42, 0.075);
  padding: 9px 14px;
}

.ep-body-row {
  transition: background 0.12s;
}

.ep-body-row:hover {
  background: #f8fafc;
}

.episodes-more-bar {
  display: flex;
  align-items: center;
  justify-content: center;
  gap: 14px;
  padding: 11px 14px;
  background: #fafafa;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
}

.episodes-more-btn {
  border: 1px solid rgba(15, 23, 42, 0.12);
  background: #ffffff;
  color: #0f172a;
  font-size: 12.5px;
  font-weight: 500;
  padding: 5px 14px;
  border-radius: 7px;
  cursor: pointer;
  transition: background 0.15s, border-color 0.15s;
}

.episodes-more-btn:hover {
  background: #f8fafc;
  border-color: rgba(15, 23, 42, 0.24);
}

.episodes-more-link {
  border: none;
  background: transparent;
  color: #64748b;
  font-size: 12px;
  cursor: pointer;
  padding: 4px 6px;
}

.episodes-more-link:hover {
  color: #0f172a;
}

.ep-idx-btn {
  border: none;
  background: transparent;
  padding: 0;
  text-align: left;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
  cursor: pointer;
}

.ep-idx-btn:hover {
  color: #2563eb;
}

.ep-mono {
  font-variant-numeric: tabular-nums;
  color: #0f172a;
}

.ep-unit {
  font-size: 12px;
  color: #64748b;
  margin-left: 3px;
}

.step-chip {
  display: inline-flex;
  align-items: center;
  padding: 1px 7px;
  border-radius: 5px;
  background: #f1f5f9;
  color: #475569;
  font-size: 11.5px;
  font-weight: 500;
  font-variant-numeric: tabular-nums;
}

.ep-time {
  font-size: 12px;
  font-variant-numeric: tabular-nums;
  color: #94a3b8;
}

.ep-summary {
  color: #64748b;
  font-size: 12.5px;
  overflow: hidden;
  text-overflow: ellipsis;
  white-space: nowrap;
}

.ep-col-actions,
.ep-actions {
  display: flex;
  justify-content: flex-end;
  align-items: center;
  gap: 4px;
}

.row-action {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 27px;
  padding: 0 8px;
  border: 1px solid transparent;
  border-radius: 6px;
  background: transparent;
  color: #475569;
  font-size: 12px;
  font-weight: 500;
  cursor: pointer;
  transition: background 0.14s, color 0.14s, border-color 0.14s;
}

.row-action.icon-only {
  padding: 0 6px;
}

.row-action:hover:not(:disabled) {
  background: #ffffff;
  border-color: rgba(15, 23, 42, 0.12);
  color: #0f172a;
}

.row-action.danger:hover:not(:disabled) {
  background: #fef2f2;
  border-color: #fecaca;
  color: #dc2626;
}

.row-action:disabled {
  opacity: 0.35;
  cursor: not-allowed;
}

.episodes-empty,
.empty-workspace {
  padding: 64px 24px;
  text-align: center;
  max-width: 500px;
  margin: 0 auto;
}

.empty-workspace {
  margin-top: 72px;
}

.empty-workspace h2 {
  margin: 0 0 10px;
  font-size: 20px;
  font-weight: 650;
  color: #0f172a;
}

.empty-workspace p,
.empty-desc {
  margin: 0 0 22px;
  font-size: 13.5px;
  color: #64748b;
  line-height: 1.65;
}

.empty-title {
  margin: 0 0 8px;
  font-size: 15px;
  font-weight: 600;
  color: #0f172a;
}

/* 弹窗 */
.modal-switches {
  display: flex;
  flex-direction: column;
  gap: 10px;
  margin-top: 4px;
}

.delete-confirm-body {
  display: flex;
  flex-direction: column;
  gap: 14px;
  padding-top: 4px;
}

.delete-confirm-alert {
  padding: 10px 12px;
  border-radius: 8px;
  background: #fef2f2;
  border: 1px solid #fecaca;
  color: #991b1b;
  font-size: 13px;
  line-height: 1.6;
}

.delete-confirm-field {
  display: flex;
  flex-direction: column;
  gap: 8px;
}

.delete-confirm-label {
  font-size: 13px;
  color: #334155;
}

.delete-confirm-label code {
  padding: 1px 6px;
  border-radius: 4px;
  background: #f1f5f9;
  color: #0f172a;
  font-family: ui-monospace, SFMono-Regular, Menlo, monospace;
}

.video-modal-title {
  display: flex;
  align-items: center;
  flex-wrap: wrap;
  gap: 10px;
}

.video-track-switch {
  display: inline-flex;
  align-items: center;
  padding: 2px;
  border-radius: 7px;
  background: #f1f5f9;
  gap: 2px;
}

.track-pill {
  border: none;
  background: transparent;
  color: #475569;
  font-size: 12px;
  font-weight: 500;
  padding: 3px 10px;
  border-radius: 5px;
  cursor: pointer;
  transition: all 0.15s ease;
}

.track-pill.active {
  background: #ffffff;
  color: #0f172a;
  box-shadow: 0 1px 2px rgba(15, 23, 42, 0.08);
}

.video-modal-meta {
  font-size: 12.5px;
  font-weight: 400;
  color: #64748b;
  font-variant-numeric: tabular-nums;
}

.video-review-wrap {
  display: flex;
  flex-direction: column;
  gap: 12px;
}

.review-video {
  width: 100%;
  border-radius: 10px;
  background: #0f172a;
  aspect-ratio: 4 / 3;
}

.video-review-footer {
  display: flex;
  align-items: center;
  justify-content: space-between;
  flex-wrap: wrap;
  gap: 10px 12px;
}

.video-review-tip {
  font-size: 12px;
  color: #64748b;
  flex: 1 1 180px;
  min-width: 0;
  line-height: 1.5;
}

.video-nav-btns {
  display: flex;
  align-items: center;
  gap: 6px;
  flex-shrink: 0;
  margin-left: auto;
}

.nav-step-btn {
  display: inline-flex;
  align-items: center;
  gap: 4px;
  height: 30px;
  padding: 0 11px;
  border: 1px solid #e2e8f0;
  border-radius: 7px;
  background: #ffffff;
  color: #0f172a;
  font-size: 12.5px;
  font-weight: 500;
  white-space: nowrap;
  flex-shrink: 0;
  cursor: pointer;
}

.nav-step-btn:hover:not(:disabled) {
  background: #f8fafc;
}

.nav-step-btn:disabled {
  opacity: 0.4;
  cursor: not-allowed;
}

@media (max-width: 900px) {
  .dataset-workspace {
    grid-template-columns: minmax(0, 1fr);
    height: auto;
    min-height: calc(100dvh - 92px);
    overflow: visible;
  }
  .dataset-canvas {
    height: auto;
    overflow: visible;
    padding: 0 14px 28px;
  }
  .canvas-header {
    flex-direction: column;
    align-items: flex-start;
    gap: 10px;
    padding: 16px 0 14px;
  }
  .title-line {
    flex-wrap: wrap;
  }
  .header-actions {
    width: 100%;
    flex-wrap: wrap;
  }
  .ghost-btn {
    white-space: nowrap;
  }
  .hero-strip {
    flex-direction: column;
    align-items: stretch;
    gap: 14px;
    padding: 16px 0;
  }
  .kpi-row {
    display: grid;
    grid-template-columns: repeat(2, minmax(0, 1fr));
    gap: 12px;
  }
  .kpi-sep {
    display: none;
  }
  .cta-btn {
    width: 100%;
    justify-content: center;
  }
  .episodes-table {
    overflow-x: auto;
    overflow-y: hidden;
    -webkit-overflow-scrolling: touch;
    touch-action: pan-x pan-y;
  }
  .ep-row {
    min-width: 680px;
  }
  .ep-header {
    position: static;
  }
}
</style>

<style>
.so101-export-popover {
  width: 244px;
  padding: 6px;
  border-radius: 13px;
  background: rgba(255, 255, 255, 0.97);
  backdrop-filter: blur(14px);
  -webkit-backdrop-filter: blur(14px);
  border: 1px solid rgba(15, 23, 42, 0.09);
  box-shadow:
    0 12px 32px -4px rgba(15, 23, 42, 0.14),
    0 4px 10px -2px rgba(15, 23, 42, 0.05);
  display: flex;
  flex-direction: column;
  gap: 4px;
  font-family: var(--font-sans, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif);
}

.so101-export-title {
  padding: 4px 9px 2px;
  font-size: 11.5px;
  font-weight: 600;
  color: #94a3b8;
  letter-spacing: 0.02em;
}

.so101-export-item {
  width: 100%;
  padding: 9px 10px;
  border: 1px solid transparent;
  border-radius: 9px;
  background: transparent;
  display: flex;
  flex-direction: column;
  gap: 3px;
  text-align: left;
  cursor: pointer;
  transition: background-color 0.14s ease, border-color 0.14s ease;
}

.so101-export-item:hover {
  background: #f8fafc;
  border-color: #e2e8f0;
}

.so101-export-head {
  display: flex;
  align-items: center;
  justify-content: space-between;
  gap: 8px;
}

.so101-export-head strong {
  font-size: 13px;
  font-weight: 600;
  color: #0f172a;
}

.so101-export-badge {
  display: inline-flex;
  align-items: center;
  height: 18px;
  padding: 0 6px;
  border-radius: 5px;
  background: #f1f5f9;
  color: #64748b;
  font-size: 11px;
  font-weight: 500;
}

.so101-export-badge.is-new {
  background: #eff6ff;
  color: #1d4ed8;
}

.so101-export-desc {
  font-size: 11.5px;
  color: #64748b;
  line-height: 1.4;
}

.so101-scene-popover {
  width: 168px;
  padding: 6px;
  border-radius: 11px;
  background: rgba(255, 255, 255, 0.98);
  backdrop-filter: blur(14px);
  -webkit-backdrop-filter: blur(14px);
  border: 1px solid rgba(15, 23, 42, 0.09);
  box-shadow:
    0 12px 28px -4px rgba(15, 23, 42, 0.14),
    0 4px 10px -2px rgba(15, 23, 42, 0.05);
  display: flex;
  flex-direction: column;
  gap: 2px;
  font-family: var(--font-sans, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif);
}

.so101-scene-title {
  padding: 4px 8px 3px;
  font-size: 11px;
  font-weight: 600;
  color: #94a3b8;
  letter-spacing: 0.02em;
}

.so101-scene-item {
  width: 100%;
  height: 32px;
  padding: 0 9px;
  border: none;
  border-radius: 7px;
  background: transparent;
  color: #0f172a;
  font-size: 12.5px;
  font-weight: 500;
  display: flex;
  align-items: center;
  gap: 8px;
  text-align: left;
  cursor: pointer;
  transition: background-color 0.14s ease;
}

.so101-scene-item:hover {
  background: #f1f5f9;
}

.so101-scene-item.active {
  background: #f8fafc;
  font-weight: 600;
}

.so101-scene-item.clear {
  margin-top: 2px;
  padding-top: 2px;
  border-top: 1px solid rgba(15, 23, 42, 0.06);
  border-radius: 0 0 7px 7px;
  color: #64748b;
  font-size: 12px;
  justify-content: center;
}

.so101-scene-dot {
  width: 7px;
  height: 7px;
  border-radius: 50%;
  flex-shrink: 0;
}

.so101-scene-dot.is-industrial {
  background: #3b82f6;
}

.so101-scene-dot.is-agriculture {
  background: #10b981;
}

.so101-scene-dot.is-home {
  background: #8b5cf6;
}

.so101-scene-label {
  flex: 1;
}

.so101-scene-check {
  font-size: 11px;
  color: #64748b;
  font-weight: 500;
}
</style>
