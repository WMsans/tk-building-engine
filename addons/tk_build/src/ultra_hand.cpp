#include "ultra_hand.h"

#include <godot_cpp/classes/camera3d.hpp>
#include <godot_cpp/classes/generic6_dof_joint3d.hpp>
#include <godot_cpp/classes/packed_scene.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_ray_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <algorithm>

using namespace godot;

static RigidBody3D *body_from_id(uint64_t p_id) {
	return Object::cast_to<RigidBody3D>(ObjectDB::get_instance(p_id));
}

static TypedArray<RID> rids_of(const std::vector<RigidBody3D *> &p_parts) {
	TypedArray<RID> out;
	for (RigidBody3D *p : p_parts) out.push_back(p->get_rid());
	return out;
}

static void own_subtree(Node *p_node, Node *p_owner) {
	for (int i = 0; i < p_node->get_child_count(); i++) {
		Node *c = p_node->get_child(i);
		c->set_owner(p_owner);
		own_subtree(c, p_owner);
	}
}

// The signed axis permutation nearest to `m` (each column rounded to its dominant unit axis).
// Returns false when two columns round to the same axis (an ambiguous ~45 degree pose).
static bool nearest_axis_basis(const Basis &p_m, Basis &r_out) {
	int used = 0;
	for (int j = 0; j < 3; j++) {
		Vector3 v = p_m.get_column(j);
		int k = v.abs().max_axis_index();
		if (used & (1 << k)) return false;
		used |= 1 << k;
		Vector3 u;
		u[k] = v[k] < 0 ? -1.0f : 1.0f;
		r_out.set_column(j, u);
	}
	return r_out.determinant() > 0.0f;
}

RigidBody3D *UltraHand::get_held() const { return body_from_id(held_id); }

Transform3D UltraHand::hold_frame() const {
	Camera3D *cam = Object::cast_to<Camera3D>(get_node_or_null(camera_path));
	if (!cam) return Transform3D();
	Transform3D c = cam->get_global_transform();
	Vector3 at = c.origin - c.basis.get_column(2).normalized() * hold_distance;
	at.y = CLAMP(at.y, c.origin.y + move_range_lower, c.origin.y + move_range_upper); // UltraHandMoveRangeUpper/Lower
	return Transform3D(c.basis.orthonormalized(), at);
}

void UltraHand::prune_bonds() {
	bonds.erase(std::remove_if(bonds.begin(), bonds.end(), [](const Bond &b) {
		return !body_from_id(b.a) || !body_from_id(b.b) || !ObjectDB::get_instance(b.joint);
	}), bonds.end());
}

std::vector<RigidBody3D *> UltraHand::assembly_of(RigidBody3D *p_body) {
	prune_bonds();
	std::vector<RigidBody3D *> out;
	if (!p_body) return out;
	out.push_back(p_body);
	// ponytail: O(parts * bonds) BFS; assemblies are capped at max_parts, so this stays tiny.
	for (size_t i = 0; i < out.size(); i++) {
		ObjectID cur(out[i]->get_instance_id());
		for (const Bond &b : bonds) {
			ObjectID next = b.a == cur ? b.b : (b.b == cur ? b.a : ObjectID());
			if (!next.is_valid()) continue;
			RigidBody3D *n = body_from_id(next);
			if (std::find(out.begin(), out.end(), n) == out.end()) out.push_back(n);
		}
	}
	return out;
}

TypedArray<RigidBody3D> UltraHand::get_assembly(RigidBody3D *p_body) {
	TypedArray<RigidBody3D> out;
	for (RigidBody3D *p : assembly_of(p_body)) out.push_back(p);
	return out;
}

void UltraHand::set_held_gravity(RigidBody3D *p_body, bool p_held) {
	uint64_t id = p_body->get_instance_id();
	if (p_held) {
		if (saved_gravity.count(id)) return;
		saved_gravity[id] = p_body->get_gravity_scale();
		p_body->set_gravity_scale(0.0f);
	} else if (saved_gravity.count(id)) {
		p_body->set_gravity_scale(saved_gravity[id]);
		saved_gravity.erase(id);
	}
}

void UltraHand::refresh_held() {
	std::vector<RigidBody3D *> now = assembly_of(get_held());
	for (ObjectID id : held) {
		RigidBody3D *b = body_from_id(id);
		if (b && std::find(now.begin(), now.end(), b) == now.end()) set_held_gravity(b, false);
	}
	held.clear();
	for (RigidBody3D *b : now) {
		set_held_gravity(b, true);
		held.push_back(ObjectID(b->get_instance_id()));
	}
}

bool UltraHand::grab() {
	release();
	Camera3D *cam = Object::cast_to<Camera3D>(get_node_or_null(camera_path));
	ERR_FAIL_NULL_V_MSG(cam, false, "UltraHand: camera_path does not point at a Camera3D.");
	Vector3 from = cam->get_global_position();
	Vector3 to = from - cam->get_global_basis().get_column(2).normalized() * max_grab_distance;
	Dictionary hit = get_world_3d()->get_direct_space_state()->intersect_ray(PhysicsRayQueryParameters3D::create(from, to));
	RigidBody3D *body = hit.is_empty() ? nullptr : Object::cast_to<RigidBody3D>(hit["collider"].operator Object *());
	if (!body || body->has_meta("tk_no_grab")) return false; // AcceptUltraHand
	hold_distance = CLAMP(from.distance_to(Vector3(hit["position"])), near_distance, far_distance);
	held_id = ObjectID(body->get_instance_id());
	hold_rel = hold_frame().affine_inverse() * body->get_global_transform();
	refresh_held();
	return true;
}

void UltraHand::release() {
	held_id = ObjectID();
	refresh_held();
}

void UltraHand::rotate_held(Vector3 p_axis, float p_steps) {
	if (!is_holding() || p_axis.is_zero_approx()) return;
	hold_rel = Transform3D(Basis(p_axis.normalized(), Math::deg_to_rad(rotate_step * p_steps))) * hold_rel;
}

void UltraHand::adjust_distance(float p_delta) {
	hold_distance = CLAMP(hold_distance + p_delta, near_distance, far_distance);
}

void UltraHand::_notification(int p_what) {
	if (p_what == NOTIFICATION_READY) set_physics_process_internal(true);
	else if (p_what == NOTIFICATION_INTERNAL_PHYSICS_PROCESS) tick(get_physics_process_delta_time());
}

void UltraHand::tick(double p_delta) {
	RigidBody3D *grabbed = get_held();
	if (!grabbed) {
		if (is_holding()) release(); // freed while held
		return;
	}
	size_t n = bonds.size();
	prune_bonds();
	if (bonds.size() != n) refresh_held();

	Transform3D target = hold_frame() * hold_rel;
	Transform3D cur = grabbed->get_global_transform();
	if (target.origin.distance_to(cur.origin) > cancel_distance) { // UltraHandCancel*Range: stuck behind something
		release();
		return;
	}
	// Every part is driven to where the grabbed part's motion carries it, so the joints carry no load.
	Transform3D delta = target * cur.affine_inverse();
	float inv_dt = 1.0f / (float)p_delta;
	for (ObjectID id : held) {
		RigidBody3D *b = body_from_id(id);
		if (!b) continue;
		Transform3D t = b->get_global_transform(), want = delta * t;
		Vector3 v = (want.origin - t.origin) * inv_dt;
		Quaternion q = (want.basis.orthonormalized() * t.basis.orthonormalized().inverse()).get_rotation_quaternion();
		if (q.w < 0) q = -q;
		float angle = q.get_angle();
		Vector3 w = angle > 1e-5f ? q.get_axis() * (angle * inv_dt) : Vector3();
		b->set_sleeping(false);
		b->set_linear_velocity(v.limit_length(max_speed));
		b->set_angular_velocity(w.limit_length(25.0f));
	}
}

bool UltraHand::test_contact(RigidBody3D *p_part, const TypedArray<RID> &p_exclude, Vector3 p_motion, Candidate &r) {
	Ref<PhysicsTestMotionParameters3D> params;
	params.instantiate();
	params->set_from(p_part->get_global_transform());
	params->set_motion(p_motion);
	params->set_margin(0.001f);
	params->set_exclude_bodies(p_exclude);
	Ref<PhysicsTestMotionResult3D> res;
	res.instantiate();
	if (!PhysicsServer3D::get_singleton()->body_test_motion(p_part->get_rid(), params, res)) return false;
	r.part = p_part;
	r.other = body_from_id(res->get_collider_id());
	r.travel = res->get_travel();
	r.point = res->get_collision_point();
	r.normal = res->get_collision_normal();
	r.exclude = p_exclude;
	return r.other != nullptr;
}

// Nearest other RigidBody3D within bond_distance of any part. intersect_shape lists everything in range; each
// RigidBody3D among them is then probed alone (everything else excluded, so a floor the part rests on cannot
// hide it): rest_info gives its surface normal, a test motion along it measures the gap and the contact point.
UltraHand::Candidate UltraHand::find_candidate(const std::vector<RigidBody3D *> &p_parts) {
	Candidate best;
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectSpaceState3D *space = get_world_3d()->get_direct_space_state();
	TypedArray<RID> own = rids_of(p_parts);
	Ref<PhysicsShapeQueryParameters3D> q;
	q.instantiate();
	q->set_margin(bond_distance);
	for (RigidBody3D *part : p_parts) {
		if (part->has_meta("tk_no_bond")) continue; // IgnoreBondConnection
		RID rid = part->get_rid();
		q->set_collision_mask(part->get_collision_mask());
		for (int i = 0; i < ps->body_get_shape_count(rid); i++) {
			q->set_shape_rid(ps->body_get_shape(rid, i));
			q->set_transform(part->get_global_transform() * ps->body_get_shape_transform(rid, i));
			q->set_exclude(own);
			TypedArray<Dictionary> hits = space->intersect_shape(q, 32);
			for (int h = 0; h < hits.size(); h++) {
				Dictionary hit = hits[h];
				RigidBody3D *other = body_from_id(uint64_t(hit["collider_id"]));
				if (!other || other->has_meta("tk_no_bond")) continue;
				TypedArray<RID> ex = own.duplicate();
				for (int k = 0; k < hits.size(); k++) {
					RID r = Dictionary(hits[k])["rid"];
					if (r != other->get_rid()) ex.push_back(r);
				}
				q->set_exclude(ex);
				Dictionary rest = space->get_rest_info(q);
				if (rest.is_empty()) continue;
				Candidate c;
				if (test_contact(part, ex, -Vector3(rest["normal"]) * (bond_distance * 2.0f), c) && c.other == other &&
						(!best.other || c.travel.length_squared() < best.travel.length_squared()))
					best = c;
			}
		}
	}
	return best;
}

Dictionary UltraHand::get_bond_candidate() {
	Dictionary d;
	if (!is_holding()) return d;
	Candidate c = find_candidate(assembly_of(get_held()));
	if (!c.other) return d;
	d["part"] = c.part;
	d["other"] = c.other;
	d["from"] = c.point - c.travel;
	d["to"] = c.point;
	d["normal"] = c.normal;
	return d;
}

void UltraHand::make_bond(RigidBody3D *p_a, RigidBody3D *p_b, Vector3 p_point) {
	// Generic6DOFJoint3D locks all six axes by default: a fixed weld.
	Generic6DOFJoint3D *j = memnew(Generic6DOFJoint3D);
	j->set_name("TKBond");
	j->set_meta("tk_bond", true);
	p_a->add_child(j);
	j->set_global_position(p_point);
	j->set_node_a(j->get_path_to(p_a));
	j->set_node_b(j->get_path_to(p_b));
	bonds.push_back({ ObjectID(p_a->get_instance_id()), ObjectID(p_b->get_instance_id()), ObjectID(j->get_instance_id()) });
}

bool UltraHand::bond() {
	RigidBody3D *grabbed = get_held();
	if (!grabbed) return false;
	std::vector<RigidBody3D *> parts = assembly_of(grabbed);
	Candidate c = find_candidate(parts);
	if (!c.other || parts.size() + assembly_of(c.other).size() > (size_t)max_parts) return false;

	auto move_all = [&](const Transform3D &t) {
		for (RigidBody3D *p : parts) p->set_global_transform(t * p->get_global_transform());
	};
	// Rotate the assembly about the part's origin when within `limit` degrees; undo it if the contact is lost.
	auto try_align = [&](const Basis &rot, float limit) {
		float angle = rot.get_rotation_quaternion().get_angle();
		if (angle < 1e-4f || angle >= Math::deg_to_rad(limit)) return;
		Vector3 pivot = c.part->get_global_position();
		Transform3D t(rot, pivot - rot.xform(pivot));
		move_all(t);
		Candidate snapped;
		if (test_contact(c.part, c.exclude, -c.normal * (bond_distance * 2.0f), snapped) && snapped.other == c.other)
			c = snapped;
		else
			move_all(t.affine_inverse());
	};
	// IgnoreBondConnectAngleAlign
	if (!c.part->has_meta("tk_no_align") && !c.other->has_meta("tk_no_align")) {
		// UltraHandAdjustNormalAngle: lay the part's nearest face flat against the target surface.
		if (adjust_normal_angle > 0.0f) {
			Basis pb = c.part->get_global_basis().orthonormalized();
			Vector3 face;
			for (int j = 0; j < 3; j++) {
				Vector3 a = pb.get_column(j) * (pb.get_column(j).dot(c.normal) > 0 ? -1.0f : 1.0f); // points into the target
				if (face.is_zero_approx() || a.dot(-c.normal) > face.dot(-c.normal)) face = a;
			}
			try_align(Basis(Quaternion(face, -c.normal)), adjust_normal_angle);
		}
		// UltraHandAdjustAxisAngle: if the part is nearly square to the target, snap it square.
		Basis pb = c.part->get_global_basis().orthonormalized(), ob = c.other->get_global_basis().orthonormalized(), s;
		if (adjust_axis_angle > 0.0f && nearest_axis_basis(ob.transposed() * pb, s))
			try_align(ob * s * pb.transposed(), adjust_axis_angle);
	}
	move_all(Transform3D(Basis(), c.travel)); // BondExtrusionReduction: close the gap exactly
	make_bond(c.part, c.other, c.point);
	hold_rel = hold_frame().affine_inverse() * grabbed->get_global_transform();
	refresh_held();
	return true;
}

int UltraHand::unbond() {
	RigidBody3D *grabbed = get_held();
	if (!grabbed) return 0;
	ObjectID g(grabbed->get_instance_id());
	int removed = 0;
	for (auto it = bonds.begin(); it != bonds.end();) {
		if (it->a != g && it->b != g) { ++it; continue; }
		if (Node *j = Object::cast_to<Node>(ObjectDB::get_instance(it->joint))) j->queue_free();
		it = bonds.erase(it);
		removed++;
	}
	refresh_held();
	return removed;
}

Dictionary UltraHand::save_blueprint(RigidBody3D *p_body) {
	Dictionary bp;
	ERR_FAIL_NULL_V(p_body, bp);
	std::vector<RigidBody3D *> parts = assembly_of(p_body);
	Transform3D root_inv = p_body->get_global_transform().affine_inverse();
	Array out_parts, out_bonds;
	for (RigidBody3D *p : parts) {
		RigidBody3D *dup = Object::cast_to<RigidBody3D>(p->duplicate());
		for (int i = dup->get_child_count() - 1; i >= 0; i--) {
			Node *c = dup->get_child(i);
			if (c->has_meta("tk_bond")) { dup->remove_child(c); memdelete(c); }
		}
		auto g = saved_gravity.find(p->get_instance_id());
		if (g != saved_gravity.end()) dup->set_gravity_scale(g->second);
		dup->set_transform(Transform3D());
		own_subtree(dup, dup);
		Ref<PackedScene> scene;
		scene.instantiate();
		Error err = scene->pack(dup);
		memdelete(dup);
		ERR_FAIL_COND_V_MSG(err != OK, Dictionary(), "UltraHand: could not pack a part.");
		Dictionary part;
		part["scene"] = scene;
		part["transform"] = root_inv * p->get_global_transform();
		out_parts.push_back(part);
	}
	auto index_of = [&](ObjectID id) {
		for (size_t i = 0; i < parts.size(); i++) if (ObjectID(parts[i]->get_instance_id()) == id) return (int)i;
		return -1;
	};
	for (const Bond &b : bonds) {
		int ia = index_of(b.a), ib = index_of(b.b);
		Node3D *j = Object::cast_to<Node3D>(ObjectDB::get_instance(b.joint));
		if (ia < 0 || ib < 0 || !j) continue;
		out_bonds.push_back(Array::make(ia, ib, root_inv.xform(j->get_global_position())));
	}
	bp["parts"] = out_parts;
	bp["bonds"] = out_bonds;
	return bp;
}

TypedArray<RigidBody3D> UltraHand::build_blueprint(const Dictionary &p_blueprint, const Transform3D &p_at, Node *p_parent) {
	TypedArray<RigidBody3D> out;
	ERR_FAIL_NULL_V(p_parent, out);
	Array parts = p_blueprint.get("parts", Array()), bps = p_blueprint.get("bonds", Array());
	std::vector<RigidBody3D *> made;
	for (int i = 0; i < parts.size(); i++) {
		Dictionary part = parts[i];
		Ref<PackedScene> scene = part["scene"];
		RigidBody3D *b = scene.is_valid() ? Object::cast_to<RigidBody3D>(scene->instantiate()) : nullptr;
		ERR_FAIL_NULL_V_MSG(b, out, "UltraHand: blueprint part is not a RigidBody3D scene.");
		p_parent->add_child(b);
		b->set_global_transform(p_at * Transform3D(part["transform"]));
		made.push_back(b);
		out.push_back(b);
	}
	for (int i = 0; i < bps.size(); i++) {
		Array b = bps[i];
		int ia = b[0], ib = b[1];
		ERR_CONTINUE(ia < 0 || ib < 0 || ia >= (int)made.size() || ib >= (int)made.size());
		make_bond(made[ia], made[ib], p_at.xform(Vector3(b[2])));
	}
	return out;
}

void UltraHand::_bind_methods() {
	ClassDB::bind_method(D_METHOD("grab"), &UltraHand::grab);
	ClassDB::bind_method(D_METHOD("release"), &UltraHand::release);
	ClassDB::bind_method(D_METHOD("is_holding"), &UltraHand::is_holding);
	ClassDB::bind_method(D_METHOD("get_held"), &UltraHand::get_held);
	ClassDB::bind_method(D_METHOD("rotate_held", "axis", "steps"), &UltraHand::rotate_held, DEFVAL(1.0f));
	ClassDB::bind_method(D_METHOD("adjust_distance", "delta"), &UltraHand::adjust_distance);
	ClassDB::bind_method(D_METHOD("bond"), &UltraHand::bond);
	ClassDB::bind_method(D_METHOD("unbond"), &UltraHand::unbond);
	ClassDB::bind_method(D_METHOD("get_bond_candidate"), &UltraHand::get_bond_candidate);
	ClassDB::bind_method(D_METHOD("get_assembly", "body"), &UltraHand::get_assembly);
	ClassDB::bind_method(D_METHOD("get_bond_count"), &UltraHand::get_bond_count);
	ClassDB::bind_method(D_METHOD("save_blueprint", "body"), &UltraHand::save_blueprint);
	ClassDB::bind_method(D_METHOD("build_blueprint", "blueprint", "at", "parent"), &UltraHand::build_blueprint);

#define TK_BIND(type, name, ...)                                                               \
	ClassDB::bind_method(D_METHOD("set_" #name, "value"), &UltraHand::set_##name);             \
	ClassDB::bind_method(D_METHOD("get_" #name), &UltraHand::get_##name);                      \
	ADD_PROPERTY(PropertyInfo(type, #name, ##__VA_ARGS__), "set_" #name, "get_" #name);
	TK_BIND(Variant::NODE_PATH, camera_path, PROPERTY_HINT_NODE_PATH_VALID_TYPES, "Camera3D")
	TK_BIND(Variant::FLOAT, max_grab_distance)
	TK_BIND(Variant::FLOAT, near_distance)
	TK_BIND(Variant::FLOAT, far_distance)
	TK_BIND(Variant::FLOAT, bond_distance)
	TK_BIND(Variant::FLOAT, adjust_axis_angle, PROPERTY_HINT_RANGE, "0,45,0.5,degrees")
	TK_BIND(Variant::FLOAT, adjust_normal_angle, PROPERTY_HINT_RANGE, "0,45,0.5,degrees")
	TK_BIND(Variant::FLOAT, move_range_upper)
	TK_BIND(Variant::FLOAT, move_range_lower)
	TK_BIND(Variant::FLOAT, rotate_step, PROPERTY_HINT_RANGE, "1,180,1,degrees")
	TK_BIND(Variant::FLOAT, cancel_distance)
	TK_BIND(Variant::FLOAT, max_speed)
	TK_BIND(Variant::INT, max_parts)
#undef TK_BIND
}
