import { ref } from 'vue'

const mobileSidebarOpen = ref(false)
let keyListenerBound = false

function bindEscListener(): void {
  if (keyListenerBound || typeof window === 'undefined') return
  keyListenerBound = true
  window.addEventListener('keydown', (e: KeyboardEvent) => {
    if (e.key === 'Escape' && mobileSidebarOpen.value) {
      mobileSidebarOpen.value = false
    }
  })
}

export function openMobileSidebar(): void {
  bindEscListener()
  mobileSidebarOpen.value = true
}

export function closeMobileSidebar(): void {
  mobileSidebarOpen.value = false
}

export function toggleMobileSidebar(): void {
  bindEscListener()
  mobileSidebarOpen.value = !mobileSidebarOpen.value
}

export function useMobileSidebar() {
  bindEscListener()
  return {
    mobileSidebarOpen,
    openMobileSidebar,
    closeMobileSidebar,
    toggleMobileSidebar,
  }
}
