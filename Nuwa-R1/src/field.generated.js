// 由 scripts/generate_field.py 从 config/field.yaml 生成，请勿手改。
// profile = web_v4 · status = inherited_unsanctioned
// 来源: Nuwa-R1/src/match.js heightAt @ c8f760e
// 注意：该剖面未经组委会有效规则/图纸核准，只是 c8f760e 继承值。
export const FIELD_PROFILE = 'web_v4'
export const FIELD_STATUS = 'inherited_unsanctioned'
export const FIELD_SOURCE = 'Nuwa-R1/src/match.js heightAt @ c8f760e'

export function heightAt(x, z) {
  const ax = Math.abs(x), az = Math.abs(z)
  if (ax <= 1.5 && az <= 1.5) return 0.9
  if (ax <= 3.0 && az <= 3.0) return 0.6
  if (!(ax >= 3.0 && ax <= 4.0 && az <= 2.7)) return 0
  if (z < 0.8) return 0.6 * ((z - (-2.7)) / 3.5)
  if (z <= 1.8) return 0.6
  if (z <= 2.1) return 0.45
  if (z <= 2.4) return 0.3
  if (z <= 2.7) return 0.15
  return 0
}
