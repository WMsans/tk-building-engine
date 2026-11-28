// UltraHandFx's default rim glow, laid over every mesh of the held build (material_overlay).
// The defaults are TotK's UltraHandVoxelRendererParam (FresnelColor, FresnelLowerEdge/UpperEdge/Threshold).
// The colour is HDR on purpose: with glow on in the Environment, it blooms. `threshold` as a floor on the
// whole body's tint is our reading; how TotK combines it is unknown.
shader_type spatial;
render_mode unshaded, blend_add, depth_draw_never, cull_back;

uniform vec4 color = vec4(5.0, 5.0, 1.5, 1.0);
uniform float lower_edge = 0.075;
uniform float upper_edge = 0.5;
uniform float threshold = 0.2;

void fragment() {
	float f = 1.0 - clamp(dot(NORMAL, VIEW), 0.0, 1.0);
	ALBEDO = color.rgb * color.a * max(smoothstep(lower_edge, upper_edge, f), threshold);
}
