import { createRouter, createWebHistory } from 'vue-router'
import type { RouteRecordRaw } from 'vue-router'

const routes: RouteRecordRaw[] = [
  { path: '/', component: () => import('./views/HomeView.vue'), meta: { title: 'SO-101 主页' } },
  { path: '/teach', redirect: '/' },
  { path: '/arm', redirect: '/' },
  {
    path: '/agent',
    component: () => import('./views/AgentView.vue'),
    meta: { title: 'SO-101 智能体控制' },
  },
  {
    path: '/dataset',
    component: () => import('./views/DatasetView.vue'),
    meta: { title: 'SO-101 ACT 数据采集' },
  },
  {
    path: '/policy',
    component: () => import('./views/PolicyView.vue'),
    meta: { title: 'SO-101 ACT 策略部署' },
  },

  { path: '/camera', redirect: { path: '/settings', query: { tab: 'camera' } } },
  {
    path: '/calibration',
    component: () => import('./views/CalibrationView.vue'),
    meta: { title: 'SO-101 标定中心' },
  },
  { path: '/grasp-calib', redirect: '/calibration' },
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
