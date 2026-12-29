import { animate } from 'motion'

export { animate }

const tapAnims = new WeakMap<HTMLElement, { stop?: () => void }>()
let globalTapInstalled = false

export function prefersReducedMotion(): boolean {
  return typeof window !== 'undefined'
    && typeof window.matchMedia === 'function'
    && window.matchMedia('(prefers-reduced-motion: reduce)').matches
}

export function springTap(el: HTMLElement | null | undefined): void {
  if (!el || prefersReducedMotion()) return
  const prev = tapAnims.get(el)
  if (prev && typeof prev.stop === 'function') {
    try {
      prev.stop()
    } catch {
      // ignore stopped animation errors
    }
  }
  const anim = animate(
    el,
    { scale: [0.95, 1] },
    { type: 'spring', stiffness: 560, damping: 24, mass: 0.65 },
  )
  tapAnims.set(el, anim)
  if (anim && typeof anim.then === 'function') {
    anim.then(
      () => {
        if (tapAnims.get(el) === anim) {
          el.style.transform = ''
          tapAnims.delete(el)
        }
      },
      () => {},
    )
  }
}

const TAP_SELECTOR = [
  '.dock-btn',
  '.account-btn',
  '.rail-toggle-btn',
  '.so101-popover-item',
  '.cta-btn',
  '.rail-icon-btn',
  '.ghost-btn',
  '.tool-btn',
  '.row-act-btn',
  '.speed-pill',
  '.flat-icon-btn',
  '.preset-btn',
  '.step-pill',
  '.ant-btn:not(.ant-btn-link):not(.ant-btn-text)',
].join(',')

export function installGlobalSpringTap(): void {
  if (globalTapInstalled || typeof document === 'undefined') return
  globalTapInstalled = true
  document.addEventListener(
    'click',
    (e: MouseEvent) => {
      const target = e.target as Element | null
      if (!target) return
      const el = target.closest(TAP_SELECTOR) as HTMLElement | null
      if (!el) return
      if (el.closest('[data-no-spring]')) return
      if ((el as HTMLButtonElement).disabled) return
      if (el.getAttribute('aria-disabled') === 'true') return
      if (el.classList.contains('ant-btn-loading')) return
      springTap(el)
    },
    { passive: true },
  )
}
