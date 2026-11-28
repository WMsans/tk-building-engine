// UltraHandFx's rim glow, laid over every mesh of a build (material_overlay): additive, a fresnel rim over a
// faint tint of the whole body. The edges are TotK's UltraHandVoxelRendererParam (FresnelLowerEdge/UpperEdge);
// `threshold` is the tint's floor (our reading of FresnelThreshold). ultra_hand_glow.tres (held: green) and
// ultra_hand_target.tres (the glue target: TotK's FresnelColor 5/5/1.5, yellow) use it. The colour is HDR on
// purpose: with glow on in the Environment, the rim blooms; color.a scales it all.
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
