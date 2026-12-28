import { Plugin } from "@opencode/plugin"

const COMMIT_COMMAND = /\bgit\b[^\n;&|]*\b(commit|merge|cherry-pick|revert|rebase)\b/i
const QUESTION = "Выполнть astra-review?"

export default Plugin.define({
  id: "tg-hud.review-policy",
  async setup(ctx) {
    await ctx.permission.hook("evaluate", (event) => {
      if (event.action !== "shell") return
      if (!event.resources.some((resource) => COMMIT_COMMAND.test(resource))) return
      event.effect = "ask"
      event.message = QUESTION
    })
  },
})
