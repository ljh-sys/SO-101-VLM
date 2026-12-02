import { createRouter, createWebHistory } from 'vue-router'
import type { RouteRecordRaw } from 'vue-router'
import { setUnauthorizedHandler } from './api'
import { clearAuthState, ensureAuthChecked } from './composables/useAuth'

const routes: RouteRecordRaw[] = [
  {
    path: '/login',
    component: () => import('./views/LoginView.vue'),
    meta: { title: '登录 · SO-101-VLM', public: true },
  },
  { path: '/', component: () => import('./views/HomeView.vue'), meta: { title: '主页 · SO-101-VLM' } },
  { path: '/teach', redirect: '/' },
  { path: '/arm', redirect: '/' },
  {
    path: '/agent',
    component: () => import('./views/AgentView.vue'),
    meta: { title: '智能体 · SO-101-VLM' },
  },
  {
    path: '/dataset',
    component: () => import('./views/DatasetView.vue'),
    meta: { title: '数采 · SO-101-VLM' },
  },
  {
    path: '/policy',
    component: () => import('./views/PolicyView.vue'),
    meta: { title: '策略 · SO-101-VLM' },
  },
  { path: '/camera', redirect: { path: '/settings', query: { tab: 'camera' } } },
  {
    path: '/calibration',
    component: () => import('./views/CalibrationView.vue'),
    meta: { title: '标定 · SO-101-VLM' },
  },
  { path: '/grasp-calib', redirect: '/calibration' },
  {
    path: '/settings',
    component: () => import('./views/SettingsView.vue'),
    meta: { title: '设置 · SO-101-VLM' },
  },
  { path: '/:pathMatch(.*)*', redirect: '/' },
]

const router = createRouter({
  history: createWebHistory(),
  routes,
})

setUnauthorizedHandler(() => {
  clearAuthState()
  if (router.currentRoute.value.path !== '/login') {
    void router.replace({ path: '/login', query: { redirect: router.currentRoute.value.fullPath } })
  }
})

router.beforeEach(async (to) => {
  const ok = await ensureAuthChecked()
  if (to.meta.public) {
    if (ok && to.path === '/login') {
      return { path: '/' }
    }
    return true
  }
  if (!ok) {
    return { path: '/login', query: { redirect: to.fullPath } }
  }
  return true
})

router.afterEach((to) => {
  document.title = (to.meta.title as string | undefined) || 'SO-101-VLM'
})

export default router
