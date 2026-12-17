#!/usr/bin/env python3
"""Linear-blend skinning for the Gazebo 11 actor .dae files (sitting.dae, sit_down.dae, ...).

Library: load(path) -> Dae;  Dae.pose(frame) -> (V, N) skinned positions / normals in the
mesh's own frame (Z up, metres). frame=None gives the bind pose (rest matrices).

COLLADA skinning:  v' = sum_i w_i * (Jworld_i @ InvBind_i @ BindShape) @ v
Jworld_i = product of the joint-node local matrices from the root node down; a joint's local
matrix is its animation sample at `frame` when animated, else its <matrix sid="transform">.
"""
import sys
import xml.etree.ElementTree as ET
import numpy as np

NS = '{http://www.collada.org/2005/11/COLLADASchema}'


def _floats(el):
    return np.array(el.text.split(), dtype=float)


class Dae(object):
    def __init__(self, path):
        self.path = path
        self.tree = ET.parse(path)
        r = self.root = self.tree.getroot()
        geom = r.find('.//%sgeometry' % NS)
        self.geom = geom
        srcs = {s.get('id'): s for s in geom.iter('%ssource' % NS)}
        self.pos_src = [s for k, s in srcs.items() if k.endswith('positions')][0]
        self.nrm_src = [s for k, s in srcs.items() if k.endswith('normals')][0]
        self.V0 = _floats(self.pos_src.find('%sfloat_array' % NS)).reshape(-1, 3)
        self.N0 = _floats(self.nrm_src.find('%sfloat_array' % NS)).reshape(-1, 3)
        skin = r.find('.//%sskin' % NS)
        self.bsm = _floats(skin.find('%sbind_shape_matrix' % NS)).reshape(4, 4)
        ssrc = {s.get('id'): s for s in skin.findall('%ssource' % NS)}
        jn = [s for k, s in ssrc.items() if k.endswith('joints')][0]
        self.jnames = jn.find('%sName_array' % NS).text.split()
        ib = [s for k, s in ssrc.items() if k.endswith('bind_poses')][0]
        self.invbind = _floats(ib.find('%sfloat_array' % NS)).reshape(-1, 4, 4)
        wsrc = [s for k, s in ssrc.items() if k.endswith('weights')][0]
        wts = _floats(wsrc.find('%sfloat_array' % NS))
        vw = skin.find('%svertex_weights' % NS)
        vcount = np.array(vw.find('%svcount' % NS).text.split(), dtype=int)
        v = np.array(vw.find('%sv' % NS).text.split(), dtype=int).reshape(-1, 2)
        nv = len(vcount)
        assert nv == len(self.V0), (nv, len(self.V0))
        self.W = np.zeros((nv, len(self.jnames)))
        k = 0
        for i, c in enumerate(vcount):
            for j in range(c):
                self.W[i, v[k, 0]] += wts[v[k, 1]]
                k += 1
        s = self.W.sum(1, keepdims=True)
        s[s == 0] = 1.0
        self.W /= s
        self.nrm_vert = np.zeros(len(self.N0), dtype=int)
        mesh = geom.find('%smesh' % NS)
        for prim in list(mesh.findall('%spolylist' % NS)) + list(mesh.findall('%striangles' % NS)):
            ins = prim.findall('%sinput' % NS)
            st = max(int(i.get('offset')) for i in ins) + 1
            ov = [int(i.get('offset')) for i in ins if i.get('semantic') == 'VERTEX'][0]
            on = [int(i.get('offset')) for i in ins if i.get('semantic') == 'NORMAL'][0]
            idx = np.array(prim.find('%sp' % NS).text.split(), dtype=int).reshape(-1, st)
            self.nrm_vert[idx[:, on]] = idx[:, ov]
        # skeleton nodes (rest local matrices + parent)
        self.rest, self.parent, self.order = {}, {}, []
        scene = r.find('.//%svisual_scene' % NS)
        for top in scene.findall('%snode' % NS):
            if top.find('.//%snode[@type="JOINT"]' % NS) is not None:
                self.skel_root = top
                self._walk(top, None, np.eye(4))
        # animations: joint -> (times, mats)
        self.anim = {}
        for a in r.iter('%sanimation' % NS):
            ch = a.find('%schannel' % NS)
            if ch is None:
                continue
            joint = ch.get('target').split('/')[0]
            srcs_a = {s.get('id'): s for s in a.findall('%ssource' % NS)}
            t = [s for k2, s in srcs_a.items() if k2.endswith('input')][0]
            o = [s for k2, s in srcs_a.items() if k2.endswith('output')][0]
            self.anim[joint] = (_floats(t.find('%sfloat_array' % NS)),
                                _floats(o.find('%sfloat_array' % NS)).reshape(-1, 4, 4))
        self.nframes = max(len(v_[0]) for v_ in self.anim.values()) if self.anim else 0

    def _walk(self, node, parent, _):
        name = node.get('sid') or node.get('id')
        m = node.find('%smatrix' % NS)
        if m is not None:
            M = _floats(m).reshape(4, 4)
        else:
            M = np.eye(4)  # top NODE: identity translate/rotate/scale here (checked)
        self.rest[name] = M
        self.parent[name] = parent
        self.order.append(name)
        for ch in node.findall('%snode' % NS):
            self._walk(ch, name, None)

    def joint_world(self, frame=None, override=None):
        """override: {joint: local 4x4} applied after the frame sample."""
        world = {}
        for n in self.order:
            L = self.rest[n]
            if frame is not None and n in self.anim:
                mats = self.anim[n][1]
                L = mats[min(frame, len(mats) - 1)]
            if override and n in override:
                L = override[n]
            p = self.parent[n]
            world[n] = L if p is None else world[p] @ L
        return world

    def pose(self, frame=None, override=None):
        world = self.joint_world(frame, override)
        S = np.stack([world[j] @ self.invbind[i] @ self.bsm for i, j in enumerate(self.jnames)])
        Vh = np.c_[self.V0, np.ones(len(self.V0))]
        # per-vertex blended matrix
        M = np.einsum('vj,jab->vab', self.W, S)
        V = np.einsum('vab,vb->va', M, Vh)[:, :3]
        # normals are indexed separately (polylist offset 1): skin each normal with the
        # matrix of a vertex that references it
        R = M[self.nrm_vert, :3, :3]
        N = np.einsum('vab,vb->va', R, self.N0)
        N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        return V, N

    def write_static(self, out, V, N, comment=''):
        """Write a static (unskinned) copy: new positions/normals, no controller/animation,
        the instance_controller replaced by instance_geometry with the same bind_material."""
        r = self.root
        fa = self.pos_src.find('%sfloat_array' % NS)
        fa.text = ' '.join('%.6g' % x for x in V.ravel())
        fn = self.nrm_src.find('%sfloat_array' % NS)
        fn.text = ' '.join('%.6g' % x for x in N.ravel())
        for lib in ('library_animations', 'library_controllers'):
            el = r.find('%s%s' % (NS, lib))
            if el is not None:
                r.remove(el)
        scene = r.find('.//%svisual_scene' % NS)
        scene.remove(self.skel_root)
        for node in scene.findall('%snode' % NS):
            ic = node.find('%sinstance_controller' % NS)
            if ic is None:
                continue
            ig = ET.SubElement(node, '%sinstance_geometry' % NS)
            ig.set('url', '#' + self.geom.get('id'))
            bm = ic.find('%sbind_material' % NS)
            if bm is not None:
                ig.append(bm)
            node.remove(ic)
        asset = r.find('%sasset' % NS)
        if comment and asset is not None:
            c = asset.find('%scontributor' % NS)
            sc = ET.SubElement(c, '%scomments' % NS)
            sc.text = comment
        ET.register_namespace('', NS[1:-1])
        self.tree.write(out, xml_declaration=True, encoding='utf-8')


def extents(V):
    return V.min(0), V.max(0)


if __name__ == '__main__':
    d = Dae(sys.argv[1])
    print('verts', len(d.V0), 'joints', len(d.jnames), 'frames', d.nframes)
    lo, hi = extents(d.V0)
    print('raw   lo', lo.round(3), 'hi', hi.round(3))
    V, _ = d.pose(None)
    print('bind  lo', V.min(0).round(3), 'hi', V.max(0).round(3))
    for f in range(0, d.nframes, max(1, d.nframes // 8)):
        V, _ = d.pose(f)
        print('frame %3d lo %s hi %s' % (f, V.min(0).round(3), V.max(0).round(3)))
