import { createRouter, createWebHistory } from 'vue-router'
import type { RouteRecordRaw } from 'vue-router'

const routes: RouteRecordRaw[] = [
  { path: '/', component: () => import('./views/TeachView.vue'), meta: { title: 'SO-101 LLM驱动机械臂数据采集系统' } },
  {
    path: '/agent',
    component: () => import('./views/AgentView.vue'),
    meta: { title: 'SO-101 智能体控制' },
  },
  {
    path: '/sim',
    component: () => import('./views/SimView.vue'),
    meta: { title: 'SO-101 MuJoCo 物理仿真' },
  },
  {
    path: '/arm',
    component: () => import('./views/ArmView.vue'),
    meta: { title: 'SO-101 机械臂姿态仿真' },
  },

  {
    path: '/camera',
    component: () => import('./views/CameraView.vue'),
    meta: { title: 'SO-101 相机' },
  },
  {
    path: '/calibration',
    component: () => import('./views/CalibrationView.vue'),
    meta: { title: 'SO-101 手眼标定' },
  },
  {
    path: '/grasp-calib',
    component: () => import('./views/GraspCalibView.vue'),
    meta: { title: 'SO-101 抓球精校' },
  },
  {
    path: '/settings',
    component: () => import('./views/SettingsView.vue'),
    meta: { title: 'SO-101 设置' },
  },
  { path: '/:pathMatch(.*)*', redirect: '/' },
]

const router = createRouter({
  history: createWebHistory(),
  routes,
})

router.afterEach((to) => {
  document.title = (to.meta.title as string | undefined) || 'SO-101 LLM驱动机械臂数据采集系统'
})

export default router
