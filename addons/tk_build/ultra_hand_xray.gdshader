// A faint see-through pass for joint glue (the joint material's next_pass): glue sealed between two flush
// faces would otherwise be hidden, and the point of joint glue is showing what is stuck to what.
shader_type spatial;
render_mode unshaded, blend_add, depth_test_disabled, depth_draw_never, cull_back;

uniform vec4 color : source_color = vec4(0.72, 0.95, 0.2, 1.0);
uniform float strength : hint_range(0.0, 2.0) = 0.35;
uniform float rim_power = 1.5;

void fragment() {
	float f = pow(1.0 - clamp(dot(NORMAL, VIEW), 0.0, 1.0), rim_power);
	ALBEDO = color.rgb * strength * (0.35 + f);
}
