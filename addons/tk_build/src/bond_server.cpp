#include "bond_server.h"

#include <godot_cpp/classes/array_mesh.hpp>
#include <godot_cpp/classes/box_shape3d.hpp>
#include <godot_cpp/classes/physics_direct_space_state3d.hpp>
#include <godot_cpp/classes/physics_server3d.hpp>
#include <godot_cpp/classes/physics_shape_query_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_parameters3d.hpp>
#include <godot_cpp/classes/physics_test_motion_result3d.hpp>
#include <godot_cpp/classes/shape3d.hpp>
#include <godot_cpp/classes/world3d.hpp>
#include <godot_cpp/core/class_db.hpp>

#include <algorithm>
#include <unordered_set>

using namespace godot;

static RigidBody3D *rb(uint64_t p_id) { return Object::cast_to<RigidBody3D>(ObjectDB::get_instance(ObjectID(p_id))); }

bool BondServer::is_assembly(Object *p_body) const { return p_body && assemblies.count(p_body->get_instance_id()); }

std::vector<uint64_t> BondServer::ids_of(RigidBody3D *p_body) const {
	if (!p_body) return {};
	uint64_t id = p_body->get_instance_id();
	auto a = assemblies.find(id);
	if (a != assemblies.end()) return a->second.parts;
	auto p = parts.find(id);
	if (p != parts.end() && p->second.assembly) return assemblies.at(p->second.assembly).parts;
	return { id };
}

Transform3D BondServer::xform_of(uint64_t p_part) const {
	auto p = parts.find(p_part);
	if (p != parts.end() && p->second.assembly)
		if (RigidBody3D *a = rb(p->second.assembly)) return a->get_global_transform() * p->second.local;
	RigidBody3D *b = rb(p_part);
	return b ? b->get_global_transform() : Transform3D();
}

AABB BondServer::world_aabb(uint64_t p_part) {
	Part &p = parts[p_part];
	if (!p.aabb_ready) {
		RigidBody3D *b = rb(p_part);
		bool first = true;
		PackedInt32Array owners = b->get_shape_owners();
		for (int32_t o : owners) {
			Transform3D ot = b->shape_owner_get_transform(o);
			for (int i = 0; i < b->shape_owner_get_shape_count(o); i++) {
				Ref<Shape3D> s = b->shape_owner_get_shape(o, i);
				Ref<ArrayMesh> m = s.is_valid() ? s->get_debug_mesh() : Ref<ArrayMesh>();
				if (m.is_null()) continue;
				AABB a = ot.xform(m->get_aabb());
				p.aabb = first ? a : p.aabb.merge(a);
				first = false;
			}
		}
		p.aabb_ready = true;
	}
	return xform_of(p_part).xform(p.aabb);
}

// A part's current pose and point velocity, taken before its assembly is torn down.
BondServer::Snap BondServer::snap(uint64_t p_part) const {
	Snap s;
	RigidBody3D *b = rb(p_part);
	s.world = xform_of(p_part);
	s.mass = b->get_mass();
	auto p = parts.find(p_part);
	RigidBody3D *sim = p != parts.end() && p->second.assembly ? rb(p->second.assembly) : b;
	if (!sim) return s;
	Vector3 com = sim->get_global_transform().xform(
			sim->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM ? sim->get_center_of_mass() : Vector3());
	s.ang = sim->get_angular_velocity();
	s.lin = sim->get_linear_velocity() + s.ang.cross(s.world.origin - com);
	return s;
}

void BondServer::absorb(uint64_t p_asm, uint64_t p_part, const Transform3D &p_frame, const Transform3D &p_world) {
	RigidBody3D *a = rb(p_asm), *b = rb(p_part);
	Part &p = parts[p_part];
	p.local = p_frame.affine_inverse() * p_world;
	PackedInt32Array owners = b->get_shape_owners();
	for (int32_t o : owners) {
		if (b->is_shape_owner_disabled(o)) continue;
		uint32_t no = a->create_shape_owner(b); // the owner object is the part: part_from_hit() relies on it
		a->shape_owner_set_transform(no, p.local * b->shape_owner_get_transform(o));
		for (int i = 0; i < b->shape_owner_get_shape_count(o); i++) a->shape_owner_add_shape(no, b->shape_owner_get_shape(o, i));
	}
	PhysicsServer3D::get_singleton()->body_set_space(b->get_rid(), RID()); // out of the simulation
	p.assembly = p_asm;
	assemblies[p_asm].parts.push_back(p_part);
}

// The assembly is filled with every shape while it is OUTSIDE the tree (not in a physics space), so the
// engine builds its compound shape once when it is added, instead of once per added shape.
uint64_t BondServer::make_assembly(const std::vector<uint64_t> &p_ids, const std::unordered_map<uint64_t, Snap> &p_snaps) {
	RigidBody3D *first = rb(p_ids[0]);
	const Transform3D frame = p_snaps.at(p_ids[0]).world;
	RigidBody3D *a = memnew(RigidBody3D);
	a->set_name("Assembly");
	a->set_transform(get_global_transform().affine_inverse() * frame);
	a->set_collision_layer(first->get_collision_layer());
	a->set_collision_mask(first->get_collision_mask());
	a->set_center_of_mass_mode(RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM);
	uint64_t id = a->get_instance_id();
	assemblies[id];
	float m = 0.0f;
	Vector3 lin, ang;
	for (uint64_t p : p_ids) {
		const Snap &s = p_snaps.at(p);
		absorb(id, p, frame, s.world);
		m += s.mass;
		lin += s.lin * s.mass; // momentum-weighted, so a moving part glued to a resting build slows down, not the reverse
		ang += s.ang * s.mass;
	}
	flush_mass(id);
	add_child(a);
	a->set_linear_velocity(lin / m);
	a->set_angular_velocity(ang / m);
	return id;
}

void BondServer::retire(uint64_t p_asm) {
	if (RigidBody3D *a = rb(p_asm)) {
		PhysicsServer3D::get_singleton()->body_set_space(a->get_rid(), RID());
		a->queue_free();
	}
	assemblies.erase(p_asm);
}

void BondServer::flush_mass(uint64_t p_asm) {
	Assembly &as = assemblies[p_asm];
	RigidBody3D *a = rb(p_asm);
	float m = 0.0f;
	Vector3 com;
	for (uint64_t id : as.parts) {
		RigidBody3D *b = rb(id);
		if (!b) continue;
		Vector3 c = b->get_center_of_mass_mode() == RigidBody3D::CENTER_OF_MASS_MODE_CUSTOM ? b->get_center_of_mass() : Vector3();
		m += b->get_mass();
		com += parts[id].local.xform(c) * b->get_mass();
	}
	if (a && m > 0.0f) {
		a->set_mass(m); // inertia stays automatic: derived from the compound shape
		a->set_center_of_mass(com / m);
	}
	as.synced = Transform3D(Basis(), Vector3(INFINITY, 0, 0)); // force a visual sync
}

// Re-weld `p_ids` (whole assemblies and lone parts, already out of their old assemblies) by connected component:
// every component of 2+ parts becomes one fresh assembly, a lone part becomes its own body again.
void BondServer::regroup(const std::vector<uint64_t> &p_ids, const std::unordered_map<uint64_t, Snap> &p_snaps) {
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	std::unordered_set<uint64_t> seen;
	for (uint64_t id : p_ids) {
		if (seen.count(id)) continue;
		std::vector<uint64_t> comp = { id };
		seen.insert(id);
		for (size_t i = 0; i < comp.size(); i++) {
			auto it = adj.find(comp[i]);
			if (it == adj.end()) continue;
			for (uint64_t n : it->second)
				if (seen.insert(n).second) comp.push_back(n);
		}
		if (comp.size() > 1) {
			make_assembly(comp, p_snaps);
			continue;
		}
		RigidBody3D *b = rb(id);
		const Snap &s = p_snaps.at(id);
		parts[id].assembly = 0;
		b->set_global_transform(s.world);
		ps->body_set_space(b->get_rid(), b->get_world_3d()->get_space());
		b->set_linear_velocity(s.lin);
		b->set_angular_velocity(s.ang);
	}
}

// Snapshot every part of the given bodies, tear their assemblies down, and regroup by the current bonds.
// Parts that were freed or left the tree while welded are forgotten here, with their bonds.
void BondServer::reweld(const std::vector<uint64_t> &p_ids) {
	std::unordered_map<uint64_t, Snap> snaps;
	std::unordered_set<uint64_t> old;
	std::vector<uint64_t> alive;
	for (uint64_t id : p_ids) {
		RigidBody3D *b = rb(id);
		auto p = parts.find(id);
		if (p != parts.end() && p->second.assembly) old.insert(p->second.assembly);
		if (!b || !b->is_inside_tree()) {
			for (uint64_t n : adj[id]) {
				std::vector<uint64_t> &v = adj[n];
				v.erase(std::remove(v.begin(), v.end(), id), v.end());
				bond_count--;
			}
			adj.erase(id);
			parts.erase(id);
			continue;
		}
		snaps[id] = snap(id);
		alive.push_back(id);
	}
	for (uint64_t a : old) retire(a);
	if (!alive.empty()) regroup(alive, snaps);
}

std::vector<uint64_t> BondServer::component(uint64_t p_part) const {
	std::vector<uint64_t> comp = { p_part };
	std::unordered_set<uint64_t> seen = { p_part };
	for (size_t i = 0; i < comp.size(); i++) {
		auto it = adj.find(comp[i]);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second)
			if (seen.insert(n).second) comp.push_back(n);
	}
	return comp;
}

bool BondServer::add_edge(uint64_t p_a, uint64_t p_b) {
	std::vector<uint64_t> &na = adj[p_a];
	if (p_a == p_b || std::find(na.begin(), na.end(), p_b) != na.end()) return false;
	na.push_back(p_b);
	adj[p_b].push_back(p_a);
	bond_count++;
	return true;
}

void BondServer::remove_edge(uint64_t p_a, uint64_t p_b) {
	for (auto [x, y] : { std::pair{ p_a, p_b }, std::pair{ p_b, p_a } }) {
		std::vector<uint64_t> &v = adj[x];
		v.erase(std::remove(v.begin(), v.end(), y), v.end());
	}
	bond_count--;
}

bool BondServer::bond(RigidBody3D *p_a, RigidBody3D *p_b) {
	ERR_FAIL_COND_V(!p_a || !p_b, false);
	Array one;
	one.push_back(Array::make(p_a, p_b));
	return bond_all(one) == 1;
}

// Add many bonds, then weld once: each affected group is rebuilt a single time however many bonds join it.
// Bonds that would grow a group past max_parts are refused (the rest are kept). Returns the bonds added.
int BondServer::bond_all(const Array &p_pairs) {
	// Union-find over the groups this batch joins, so the max_parts check is O(1) per bond. A group starts
	// as an existing assembly (keyed by its id) or a lone part.
	std::unordered_map<uint64_t, uint64_t> up;
	std::unordered_map<uint64_t, size_t> size;
	auto group = [&](uint64_t part) {
		auto p = parts.find(part);
		uint64_t g = p != parts.end() && p->second.assembly ? p->second.assembly : part;
		if (!up.count(g)) {
			up[g] = g;
			size[g] = g == part ? 1 : assemblies[g].parts.size();
		}
		while (up[g] != g) g = up[g] = up[up[g]];
		return g;
	};
	std::vector<uint64_t> touched;
	int added = 0;
	for (int i = 0; i < p_pairs.size(); i++) {
		Array pair = p_pairs[i];
		RigidBody3D *a = Object::cast_to<RigidBody3D>(pair[0]), *b = Object::cast_to<RigidBody3D>(pair[1]);
		ERR_CONTINUE(!a || !b || is_assembly(a) || is_assembly(b) || !a->is_inside_tree() || !b->is_inside_tree());
		uint64_t ia = a->get_instance_id(), ib = b->get_instance_id();
		uint64_t ga = group(ia), gb = group(ib);
		if (ga != gb && size[ga] + size[gb] > (size_t)max_parts) continue;
		if (!add_edge(ia, ib)) continue;
		if (ga != gb) {
			up[gb] = ga;
			size[ga] += size[gb];
		}
		added++;
		touched.push_back(ia);
		touched.push_back(ib);
	}
	if (!added) return 0;
	std::vector<uint64_t> ids;
	std::unordered_set<uint64_t> in;
	for (uint64_t t : touched)
		if (!in.count(t))
			for (uint64_t id : component(t))
				if (in.insert(id).second) ids.push_back(id);
	reweld(ids);
	return added;
}

int BondServer::unbond(RigidBody3D *p_part) {
	ERR_FAIL_NULL_V(p_part, 0);
	uint64_t id = p_part->get_instance_id();
	auto it = adj.find(id);
	if (it == adj.end() || it->second.empty()) return 0;
	std::vector<uint64_t> group = ids_of(p_part);
	std::vector<uint64_t> nbrs = it->second;
	for (uint64_t o : nbrs) remove_edge(id, o);
	reweld(group);
	return (int)nbrs.size();
}

RigidBody3D *BondServer::body_of(RigidBody3D *p_part) const {
	if (!p_part) return nullptr;
	auto p = parts.find(p_part->get_instance_id());
	return p != parts.end() && p->second.assembly ? rb(p->second.assembly) : p_part;
}

RigidBody3D *BondServer::part_from_hit(Object *p_collider, int p_shape) const {
	RigidBody3D *c = Object::cast_to<RigidBody3D>(p_collider);
	if (!c || !is_assembly(c)) return c;
	if (p_shape < 0 || p_shape >= PhysicsServer3D::get_singleton()->body_get_shape_count(c->get_rid())) return nullptr;
	return Object::cast_to<RigidBody3D>(c->shape_owner_get_owner(c->shape_find_owner(p_shape)));
}

TypedArray<RigidBody3D> BondServer::get_parts(RigidBody3D *p_part_or_body) const {
	TypedArray<RigidBody3D> out;
	for (uint64_t id : ids_of(p_part_or_body))
		if (RigidBody3D *b = rb(id)) out.push_back(b);
	return out;
}

Array BondServer::get_bond_pairs(const TypedArray<RigidBody3D> &p_parts) const {
	std::unordered_map<uint64_t, int> index;
	for (int i = 0; i < p_parts.size(); i++) index[Object::cast_to<Object>(p_parts[i])->get_instance_id()] = i;
	Array out;
	for (auto &[id, i] : index) {
		auto it = adj.find(id);
		if (it == adj.end()) continue;
		for (uint64_t n : it->second) {
			auto j = index.find(n);
			if (j != index.end() && j->second > i) out.push_back(Array::make(i, j->second));
		}
	}
	return out;
}

Transform3D BondServer::get_part_transform(RigidBody3D *p_part) const {
	return p_part ? xform_of(p_part->get_instance_id()) : Transform3D();
}

// Nearest other body within p_distance of p_body (a lone part or an assembly of up to max_parts).
// Querying every part every frame would cost max_parts shape queries; instead:
//   1. one box query over the whole build finds the few bodies nearby,
//   2. per body, cached part AABBs pick the 4 nearest parts (plain math, no physics),
//   3. only those parts get a rest_info probe (for the direction) and a test motion of the WHOLE body
//      along it, which yields the exact gap and which part touches which.
Dictionary BondServer::find_bond(RigidBody3D *p_body, float p_distance) {
	Dictionary best;
	ERR_FAIL_NULL_V(p_body, best);
	PhysicsServer3D *ps = PhysicsServer3D::get_singleton();
	PhysicsDirectSpaceState3D *space = get_world_3d()->get_direct_space_state();
	std::vector<uint64_t> held = ids_of(p_body);
	std::vector<AABB> boxes;
	AABB all;
	for (size_t i = 0; i < held.size(); i++) {
		boxes.push_back(world_aabb(held[i]));
		all = i ? all.merge(boxes[i]) : boxes[i];
	}
	Ref<BoxShape3D> box;
	box.instantiate();
	box->set_size(all.size + Vector3(2, 2, 2) * p_distance);
	Ref<PhysicsShapeQueryParameters3D> q;
	q.instantiate();
	q->set_shape(box);
	q->set_transform(Transform3D(Basis(), all.get_center()));
	q->set_collision_mask(p_body->get_collision_mask());
	q->set_exclude(TypedArray<RID>::make(p_body->get_rid()));
	TypedArray<Dictionary> hits = space->intersect_shape(q, 64);

	std::vector<RID> hit_rids;
	std::vector<RigidBody3D *> others;
	for (int h = 0; h < hits.size(); h++) {
		Dictionary hit = hits[h];
		hit_rids.push_back(hit["rid"]);
		if (RigidBody3D *o = Object::cast_to<RigidBody3D>(ObjectDB::get_instance(ObjectID(uint64_t(hit["collider_id"])))))
			if (std::find(others.begin(), others.end(), o) == others.end()) others.push_back(o);
	}

	Ref<PhysicsShapeQueryParameters3D> rq;
	rq.instantiate();
	rq->set_margin(p_distance);
	rq->set_collision_mask(p_body->get_collision_mask());
	Ref<PhysicsTestMotionParameters3D> mp;
	mp.instantiate();
	mp->set_margin(0.001f);
	Ref<PhysicsTestMotionResult3D> res;
	res.instantiate();
	float best_d = INFINITY;

	for (RigidBody3D *o : others) {
		TypedArray<RID> ex;
		ex.push_back(p_body->get_rid());
		for (const RID &r : hit_rids)
			if (r != o->get_rid()) ex.push_back(r);
		AABB oa;
		std::vector<uint64_t> oids = ids_of(o);
		for (size_t i = 0; i < oids.size(); i++) oa = i ? oa.merge(world_aabb(oids[i])) : world_aabb(oids[i]);
		std::vector<std::pair<float, size_t>> near;
		for (size_t i = 0; i < held.size(); i++)
			if (boxes[i].grow(p_distance).intersects(oa)) near.push_back({ boxes[i].get_center().distance_squared_to(oa.get_center()), i });
		size_t n = std::min<size_t>(near.size(), 4); // ponytail: 4 nearest by AABB centre; a long thin part can be misranked
		std::partial_sort(near.begin(), near.begin() + n, near.end());
		for (size_t k = 0; k < n; k++) {
			RigidBody3D *part = rb(held[near[k].second]);
			if (!part || part->has_meta("tk_no_bond")) continue;
			Transform3D px = xform_of(held[near[k].second]);
			PackedInt32Array owners = part->get_shape_owners();
			for (int32_t ow : owners) {
				for (int i = 0; i < part->shape_owner_get_shape_count(ow); i++) {
					rq->set_shape_rid(part->shape_owner_get_shape(ow, i)->get_rid());
					rq->set_transform(px * part->shape_owner_get_transform(ow));
					rq->set_exclude(ex);
					Dictionary rest = space->get_rest_info(rq);
					if (rest.is_empty()) continue;
					mp->set_from(p_body->get_global_transform());
					mp->set_motion(-Vector3(rest["normal"]) * (p_distance * 2.0f));
					mp->set_exclude_bodies(ex);
					if (!ps->body_test_motion(p_body->get_rid(), mp, res) || res->get_collider_id() != o->get_instance_id()) continue;
					float d = res->get_travel().length();
					if (d >= best_d) continue;
					RigidBody3D *mine = part_from_hit(p_body, res->get_collision_local_shape());
					RigidBody3D *theirs = part_from_hit(o, res->get_collider_shape());
					if (!mine || !theirs || theirs->has_meta("tk_no_bond") || mine->has_meta("tk_no_bond")) continue;
					best_d = d;
					best["part"] = mine;
					best["other"] = theirs;
					best["other_body"] = o;
					best["travel"] = res->get_travel();
					best["point"] = res->get_collision_point();
					best["normal"] = res->get_collision_normal();
					best["from"] = res->get_collision_point() - res->get_travel();
				}
			}
		}
	}
	return best;
}

void BondServer::sync() {
	std::vector<uint64_t> broken;
	for (auto &[id, as] : assemblies) {
		RigidBody3D *a = rb(id);
		if (!a) { broken.push_back(id); continue; }
		Transform3D t = a->get_global_transform();
		if (t == as.synced) continue; // asleep or still: nothing to move
		as.synced = t;
		for (uint64_t p : as.parts) {
			RigidBody3D *b = rb(p);
			if (!b) { broken.push_back(id); break; }
			b->set_global_transform(t * parts[p].local);
		}
	}
	for (uint64_t id : broken) {
		auto it = assemblies.find(id);
		if (it != assemblies.end()) reweld(std::vector<uint64_t>(it->second.parts));
	}
}

void BondServer::_notification(int p_what) {
	switch (p_what) {
		case NOTIFICATION_READY:
			set_process_internal(true);
			break;
		case NOTIFICATION_INTERNAL_PROCESS:
			sync();
			break;
	}
}

void BondServer::_bind_methods() {
	ClassDB::bind_method(D_METHOD("bond", "a", "b"), &BondServer::bond);
	ClassDB::bind_method(D_METHOD("bond_all", "pairs"), &BondServer::bond_all);
	ClassDB::bind_method(D_METHOD("unbond", "part"), &BondServer::unbond);
	ClassDB::bind_method(D_METHOD("body_of", "part"), &BondServer::body_of);
	ClassDB::bind_method(D_METHOD("part_from_hit", "collider", "shape"), &BondServer::part_from_hit);
	ClassDB::bind_method(D_METHOD("is_assembly", "body"), &BondServer::is_assembly);
	ClassDB::bind_method(D_METHOD("get_parts", "part_or_body"), &BondServer::get_parts);
	ClassDB::bind_method(D_METHOD("get_bond_pairs", "parts"), &BondServer::get_bond_pairs);
	ClassDB::bind_method(D_METHOD("get_part_transform", "part"), &BondServer::get_part_transform);
	ClassDB::bind_method(D_METHOD("get_bond_count"), &BondServer::get_bond_count);
	ClassDB::bind_method(D_METHOD("find_bond", "body", "distance"), &BondServer::find_bond);
	ClassDB::bind_method(D_METHOD("set_max_parts", "value"), &BondServer::set_max_parts);
	ClassDB::bind_method(D_METHOD("get_max_parts"), &BondServer::get_max_parts);
	ADD_PROPERTY(PropertyInfo(Variant::INT, "max_parts"), "set_max_parts", "get_max_parts");
}
