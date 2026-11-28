// UltraHandFx's glue: translucent, glossy goo with a bright rim. Two looks, chosen by `bridge`:
// - bridge (the preview, on 1 m cylinders along Y; UV2.x numbers them, 0 = the main column, 1+ = thin
//   strings beside it): a round dollop of goo centred on each contact point, running on into the part
//   (instance `embed`: the share of the length inside each part), so whatever the part's surface is there
//   (a face, an edge, a corner) cuts it; between them it necks and sags as it stretches (instance
//   `stretch`, 0..1: the gap over the bond reach; TotK thins its glue the same way, StretchContractionRate),
//   with a slow wobble;
// - splat (joint glue, on a sphere squashed along its normal): a lumpy blob around the joint.
// Both fade out where they meet other geometry (`contact_fade` metres, read from the depth buffer, as
// Godot's proximity fade does), so the goo melts into the surfaces instead of ending on a hard edge.
// Our own shader; every look is a uniform, and a game can swap the material out entirely.
shader_type spatial;
render_mode blend_mix, depth_draw_never, cull_back; // no depth prepass: the contact fade reads the scene's depth, not the goo's

uniform vec4 goo_color : source_color = vec4(0.72, 0.95, 0.2, 0.8);
uniform vec4 rim_color : source_color = vec4(0.95, 1.0, 0.6, 1.0);
uniform float rim_power = 2.5;
uniform float rim_energy = 2.5;
uniform float glow = 0.5; // emission of the goo's own colour, so it reads in shade
uniform float roughness : hint_range(0.0, 1.0) = 0.12;
uniform bool bridge = true;
uniform float neck : hint_range(0.05, 1.0) = 0.4; // middle width at full stretch, of the ends'
uniform float end_bulge = 2.2; // the dollops' width at each contact, of the column's
uniform float wobble = 0.12;
uniform float wobble_speed = 3.0;
uniform float sag = 0.25; // droop at full stretch, of the gap
uniform float strand_width = 0.25; // the strings' width, of the column's
uniform float strand_offset = 0.85; // how far the strings sit from the axis (the column is 0.5 wide)
uniform float lumpiness = 0.35; // splat edge bumps
uniform float contact_fade = 0.12;
uniform sampler2D depth_tex : hint_depth_texture, filter_nearest;
uniform float rim_thin = 0.4; // how much the dollops thin out right at the surfaces
instance uniform float stretch = 0.0;
instance uniform float embed = 0.0;
varying float v_end; // 0 in the middle of the bridge, 1 at the surfaces (more inside the parts)

float smax(float a, float b, float k) {
	float h = max(k - abs(a - b), 0.0) / k;
	return max(a, b) + h * h * k * 0.25;
}

// The column's width (of its own, 1 = the mesh's) at x = |t|: `s` is where the surfaces are, `rt` the dollop
// radius, both in t units.
float column(float x, float s, float rt, float mid) {
	float neckw = x <= s ? mix(mid, 1.0, pow(x / s, 4.0)) : 0.0;
	float q = (x - s) / rt;
	float dollop = end_bulge * sqrt(max(0.0, 1.0 - q * q));
	return smax(neckw, dollop, 0.3);
}

void vertex() {
	if (bridge) {
		float len = length(MODEL_MATRIX[1].xyz); // metres along the bridge, the embedded ends included
		float wid = length(MODEL_MATRIX[0].xyz); // metres across the mesh's 1 m
		float t = VERTEX.y; // -0.5..0.5
		float x = abs(t);
		float s = max(0.5 - embed, 1e-3); // the surfaces, in t
		float rt = 0.5 * end_bulge * wid / max(len, 1e-3); // a round dollop: its radius in t
		float e = min(x / s, 1.0);
		v_end = x / s;
		float id = UV2.x;
		float bell = 1.0 - e * e;
		float a = atan(VERTEX.z, VERTEX.x);
		float wob = 1.0 + wobble * (1.0 - e) * sin(TIME * wobble_speed + t * 9.0 + a * 2.0 + id * 2.0);
		float droop = sag * stretch * bell;
		vec3 radial = normalize(vec3(VERTEX.x, 0.0, VERTEX.z) + vec3(1e-5, 0.0, 0.0));
		float mid = mix(1.0, neck, stretch);
		if (id < 0.5) {
			VERTEX.xz *= column(x, s, rt, mid) * wob;
			// the normal follows the profile (radius 0.5 * column, its slope along t), so the dollops shade round
			float slope = 0.5 * (column(x + 0.002, s, rt, mid) - column(max(x - 0.002, 0.0), s, rt, mid)) / 0.004;
			NORMAL = normalize(radial - vec3(0.0, slope * sign(t), 0.0));
		} else {
			float ang = id * 2.4 + 0.6;
			vec2 side = vec2(cos(ang), sin(ang)) * strand_offset * (1.0 - 0.6 * smoothstep(0.5, 1.0, e));
			float w = strand_width * mix(1.0, 0.55, stretch * bell) * (1.0 + 2.0 * pow(e, 6.0));
			w *= x <= s ? 1.0 : max(0.0, 1.0 - (x - s) / max(embed, 1e-3)); // close inside the part
			VERTEX.xz = VERTEX.xz * w * wob + side;
			droop *= 1.6; // thin strings hang lower
		}
		// sag along world down, in metres of the gap: undo the node's stretch to get there
		VERTEX += (inverse(MODEL_MATRIX) * vec4(0.0, -droop * len * (1.0 - 2.0 * embed), 0.0, 0.0)).xyz;
	} else {
		v_end = 0.0;
		vec3 p = VERTEX * 2.0; // unit sphere
		float n = sin(p.x * 7.0 + p.z * 3.0) * sin(p.z * 6.0 - p.x * 4.0) + 0.5 * sin(p.x * 13.0 + p.z * 11.0);
		VERTEX += NORMAL * lumpiness * 0.25 * n * (1.0 - abs(NORMAL.y));
	}
}

void fragment() {
	float f = pow(1.0 - clamp(dot(NORMAL, VIEW), 0.0, 1.0), rim_power);
	ALBEDO = goo_color.rgb;
	ROUGHNESS = roughness;
	SPECULAR = 0.9;
	EMISSION = goo_color.rgb * glow + rim_color.rgb * f * rim_energy;
	float a = clamp(goo_color.a + f * 0.5, 0.0, 1.0);
	a *= 1.0 - rim_thin * smoothstep(0.85, 1.0, v_end);
	// soft contact: fade out within contact_fade of whatever is behind (Godot's proximity fade)
	float d = textureLod(depth_tex, SCREEN_UV, 0.0).r;
	vec4 behind = INV_PROJECTION_MATRIX * vec4(SCREEN_UV * 2.0 - 1.0, d, 1.0);
	behind.xyz /= behind.w;
	a *= clamp(1.0 - smoothstep(behind.z + contact_fade, behind.z, VERTEX.z), 0.0, 1.0);
	ALPHA = a;
}
