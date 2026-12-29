import { createRouter, createWebHistory } from 'vue-router'
import type { RouteRecordRaw } from 'vue-router'
import { setUnauthorizedHandler } from './api'
import { clearAuthState, ensureAuthChecked, getAuthCheckedSync } from './composables/useAuth'

const routeLoaders: Record<string, () => Promise<unknown>> = {
  '/': () => import('./views/HomeView.vue'),
  '/agent': () => import('./views/AgentView.vue'),
  '/dataset': () => import('./views/DatasetView.vue'),
  '/policy': () => import('./views/PolicyView.vue'),
  '/calibration': () => import('./views/CalibrationView.vue'),
  '/settings': () => import('./views/SettingsView.vue'),
}

const prefetchedRoutes = new Set<string>()

export function prefetchRoute(path: string): void {
  if (prefetchedRoutes.has(path)) return
  const loader = routeLoaders[path]
  if (!loader) return
  prefetchedRoutes.add(path)
  void loader().catch(() => {
    prefetchedRoutes.delete(path)
  })
}

const routes: RouteRecordRaw[] = [
  {
    path: '/login',
    component: () => import('./views/LoginView.vue'),
    meta: { title: '登录 · SO-101-VLM', public: true },
  },
  { path: '/', component: routeLoaders['/'], meta: { title: '主页 · SO-101-VLM' } },
  { path: '/teach', redirect: '/' },
  { path: '/arm', redirect: '/' },
  {
    path: '/agent',
    component: routeLoaders['/agent'],
    meta: { title: '智能体 · SO-101-VLM' },
  },
  {
    path: '/dataset',
    component: routeLoaders['/dataset'],
    meta: { title: '数采 · SO-101-VLM' },
  },
  {
    path: '/policy',
    component: routeLoaders['/policy'],
    meta: { title: '策略 · SO-101-VLM' },
  },
  { path: '/camera', redirect: { path: '/settings', query: { tab: 'camera' } } },
  {
    path: '/calibration',
    component: routeLoaders['/calibration'],
    meta: { title: '标定 · SO-101-VLM' },
  },
  { path: '/grasp-calib', redirect: '/calibration' },
  {
    path: '/settings',
    component: routeLoaders['/settings'],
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

function resolveAuthGuard(to: { path: string; fullPath: string; meta: Record<string, unknown> }, ok: boolean) {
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
}

router.beforeEach((to) => {
  const cached = getAuthCheckedSync()
  if (cached !== null) {
    return resolveAuthGuard(to, cached)
  }
  return ensureAuthChecked().then((ok) => resolveAuthGuard(to, ok))
})

router.afterEach((to) => {
  document.title = (to.meta.title as string | undefined) || 'SO-101-VLM'
})

export default router
