import { createApp } from 'vue'
import { message, notification } from 'ant-design-vue'
import App from './App.vue'
import router from './router'
import 'ant-design-vue/dist/reset.css'
import './styles.css'
import { installGlobalSpringTap } from './utils/motionKit'

message.config({ top: '68px', duration: 1, maxCount: 2 })
notification.config({ duration: 1 })

installGlobalSpringTap()

const app = createApp(App).use(router)
void router.isReady().then(() => {
  app.mount('#app')
})
