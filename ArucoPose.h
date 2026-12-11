// Fait avec Clause
// ArucoPose.h — estimation de distance / angle d'un marqueur ArUco
// à partir des 4 coins renvoyés par ArucoLite (sans OpenCV).
//
// Principe : homographie plan du marqueur -> image (4 points),
// puis décomposition H = K [r1 r2 t] pour obtenir rotation + translation.
//
// Repère caméra (convention OpenCV) : x vers la droite, y vers le bas,
// z vers l'avant (axe optique). Unités = celles de marker_size (ex. mètres).
//
// Utilisation :
//   CameraIntrinsics cam = { fx, fy, cx, cy };
//   ArucoPose pose;
//   if (aruco_estimate_pose(Aruco.result[i].pt, MARKER_SIZE, cam, pose)) {
//       pose.distance, pose.bearing_deg, pose.yaw_deg ...
//   }
#ifndef ARUCO_POSE_H
#define ARUCO_POSE_H

#include <math.h>

struct CameraIntrinsics {
	float fx, fy;   // focales en pixels
	float cx, cy;   // centre optique en pixels (≈ largeur/2, hauteur/2)
};

struct ArucoPose {
	float t[3];        // position du centre du marqueur dans le repère caméra
	float R[3][3];     // rotation marqueur -> caméra (colonnes = axes X,Y,Z du marqueur)
	float distance;    // distance caméra -> centre du marqueur (norme de t)
	float forward;     // distance "devant" la caméra (t[2])
	float bearing_deg; // angle horizontal vers le marqueur (+ = marqueur à droite)
	float elevation_deg; // angle vertical vers le marqueur (+ = marqueur au-dessus)
	float yaw_deg;     // rotation du marqueur autour de l'axe vertical
	                   // 0 = vu de face ; > 0 = son bord droit (dans l'image)
	                   // est plus proche de la caméra que son bord gauche
};

// Résout A x = b (n <= 8) par élimination de Gauss avec pivot partiel.
static bool aruco_pose_solve(float A[8][9], int n, float x[8])
{
	for (int c = 0; c < n; c++) {
		int p = c;
		for (int r = c + 1; r < n; r++)
			if (fabsf(A[r][c]) > fabsf(A[p][c])) p = r;
		if (fabsf(A[p][c]) < 1e-9f) return false;
		if (p != c)
			for (int k = 0; k <= n; k++) { float tmp = A[c][k]; A[c][k] = A[p][k]; A[p][k] = tmp; }
		for (int r = c + 1; r < n; r++) {
			float f = A[r][c] / A[c][c];
			for (int k = c; k <= n; k++) A[r][k] -= f * A[c][k];
		}
	}
	for (int r = n - 1; r >= 0; r--) {
		float s = A[r][n];
		for (int k = r + 1; k < n; k++) s -= A[r][k] * x[k];
		x[r] = s / A[r][r];
	}
	return true;
}

// ---------- affinage (Gauss-Newton sur l'erreur de reprojection) ----------

static void aruco_pose_rodrigues(const float w[3], float R[3][3])
{
	float th = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
	if (th < 1e-9f) {
		for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[i][j] = (i == j);
		return;
	}
	float k[3] = { w[0]/th, w[1]/th, w[2]/th };
	float c = cosf(th), s = sinf(th), v = 1 - c;
	R[0][0] = c + k[0]*k[0]*v;      R[0][1] = k[0]*k[1]*v - k[2]*s; R[0][2] = k[0]*k[2]*v + k[1]*s;
	R[1][0] = k[1]*k[0]*v + k[2]*s; R[1][1] = c + k[1]*k[1]*v;      R[1][2] = k[1]*k[2]*v - k[0]*s;
	R[2][0] = k[2]*k[0]*v - k[1]*s; R[2][1] = k[2]*k[1]*v + k[0]*s; R[2][2] = c + k[2]*k[2]*v;
}

// résidus (8) en coordonnées normalisées pour R = R0 * exp(p[0..2]), t = p[3..5]
static float aruco_pose_residuals(const float R0[3][3], const float p[6],
                                  const float X[4], const float Y[4],
                                  const float u[4], const float v[4], float res[8])
{
	float dR[3][3], R[3][3];
	aruco_pose_rodrigues(p, dR);
	for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
		R[i][j] = R0[i][0]*dR[0][j] + R0[i][1]*dR[1][j] + R0[i][2]*dR[2][j];
	float err = 0;
	for (int i = 0; i < 4; i++) {
		float x = R[0][0]*X[i] + R[0][1]*Y[i] + p[3];
		float y = R[1][0]*X[i] + R[1][1]*Y[i] + p[4];
		float z = R[2][0]*X[i] + R[2][1]*Y[i] + p[5];
		if (z < 1e-6f) z = 1e-6f;
		res[2*i]   = x / z - u[i];
		res[2*i+1] = y / z - v[i];
		err += res[2*i]*res[2*i] + res[2*i+1]*res[2*i+1];
	}
	return err;
}

// affine (R, t) en place ; renvoie l'erreur quadratique finale
static float aruco_pose_refine(float R[3][3], float t[3],
                               const float X[4], const float Y[4],
                               const float u[4], const float v[4], int iters = 15)
{
	float res[8], res2[8], J[8][6];
	for (int it = 0; it < iters; it++) {
		float p[6] = { 0, 0, 0, t[0], t[1], t[2] };
		float err = aruco_pose_residuals(R, p, X, Y, u, v, res);
		for (int k = 0; k < 6; k++) {          // jacobienne numérique
			float q[6]; for (int m = 0; m < 6; m++) q[m] = p[m];
			float eps = (k < 3) ? 1e-4f : 1e-4f * (fabsf(t[2]) + 1e-3f);
			q[k] += eps;
			aruco_pose_residuals(R, q, X, Y, u, v, res2);
			for (int r = 0; r < 8; r++) J[r][k] = (res2[r] - res[r]) / eps;
		}
		// (J^T J + lambda I) dp = -J^T r
		float A[8][9];
		for (int a = 0; a < 6; a++) {
			for (int b = 0; b < 6; b++) {
				float s = 0; for (int r = 0; r < 8; r++) s += J[r][a] * J[r][b];
				A[a][b] = s;
			}
			A[a][a] *= 1.001f; A[a][a] += 1e-12f;
			float g = 0; for (int r = 0; r < 8; r++) g += J[r][a] * res[r];
			A[a][6] = -g;
		}
		// la colonne 6 sert de second membre pour n = 6
		float dp[8];
		if (!aruco_pose_solve(A, 6, dp)) break;
		float pn[6]; for (int m = 0; m < 6; m++) pn[m] = p[m] + dp[m];
		float errn = aruco_pose_residuals(R, pn, X, Y, u, v, res2);
		if (errn >= err) break;
		float dR[3][3], Rn[3][3];
		aruco_pose_rodrigues(pn, dR);
		for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
			Rn[i][j] = R[i][0]*dR[0][j] + R[i][1]*dR[1][j] + R[i][2]*dR[2][j];
		for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) R[i][j] = Rn[i][j];
		t[0] = pn[3]; t[1] = pn[4]; t[2] = pn[5];
		if (err - errn < 1e-14f) break;
	}
	float p0[6] = { 0, 0, 0, t[0], t[1], t[2] };
	return aruco_pose_residuals(R, p0, X, Y, u, v, res);
}

// pts : les 4 coins ArucoLite (pt[0]=haut-gauche, puis sens horaire).
// PT doit avoir des membres .x et .y (pt2d_t d'ArucoLite convient).
template <typename PT>
bool aruco_estimate_pose(const PT pts[4], float marker_size,
                         const CameraIntrinsics &cam, ArucoPose &out)
{
	const float h = marker_size * 0.5f;
	// coins du marqueur dans son propre repère (X droite, Y haut, Z=0)
	const float X[4] = { -h,  h,  h, -h };
	const float Y[4] = {  h,  h, -h, -h };

	// coordonnées image normalisées (on retire K)
	float u[4], v[4];
	for (int i = 0; i < 4; i++) {
		u[i] = (pts[i].x - cam.cx) / cam.fx;
		v[i] = (pts[i].y - cam.cy) / cam.fy;
	}

	// homographie : [u v 1]^T ~ H [X Y 1]^T, avec H[2][2] = 1
	float A[8][9];
	for (int i = 0; i < 4; i++) {
		float *r1 = A[2 * i], *r2 = A[2 * i + 1];
		r1[0] = X[i]; r1[1] = Y[i]; r1[2] = 1; r1[3] = 0; r1[4] = 0; r1[5] = 0;
		r1[6] = -u[i] * X[i]; r1[7] = -u[i] * Y[i]; r1[8] = u[i];
		r2[0] = 0; r2[1] = 0; r2[2] = 0; r2[3] = X[i]; r2[4] = Y[i]; r2[5] = 1;
		r2[6] = -v[i] * X[i]; r2[7] = -v[i] * Y[i]; r2[8] = v[i];
	}
	float hv[8];
	if (!aruco_pose_solve(A, 8, hv)) return false;
	float H[3][3] = { { hv[0], hv[1], hv[2] },
	                  { hv[3], hv[4], hv[5] },
	                  { hv[6], hv[7], 1.0f } };

	// H = s [r1 r2 t]
	float n1 = sqrtf(H[0][0]*H[0][0] + H[1][0]*H[1][0] + H[2][0]*H[2][0]);
	float n2 = sqrtf(H[0][1]*H[0][1] + H[1][1]*H[1][1] + H[2][1]*H[2][1]);
	if (n1 < 1e-9f || n2 < 1e-9f) return false;
	float s = 2.0f / (n1 + n2);
	if (H[2][2] < 0) s = -s; // le marqueur doit être devant la caméra (tz > 0)

	float r1[3], r2[3], r3[3], t[3];
	for (int k = 0; k < 3; k++) {
		r1[k] = H[k][0] * s;
		r2[k] = H[k][1] * s;
		t[k]  = H[k][2] * s;
	}
	// ré-orthonormalisation (Gram-Schmidt)
	float nr1 = sqrtf(r1[0]*r1[0] + r1[1]*r1[1] + r1[2]*r1[2]);
	for (int k = 0; k < 3; k++) r1[k] /= nr1;
	float d = r1[0]*r2[0] + r1[1]*r2[1] + r1[2]*r2[2];
	for (int k = 0; k < 3; k++) r2[k] -= d * r1[k];
	float nr2 = sqrtf(r2[0]*r2[0] + r2[1]*r2[1] + r2[2]*r2[2]);
	for (int k = 0; k < 3; k++) r2[k] /= nr2;
	r3[0] = r1[1]*r2[2] - r1[2]*r2[1];
	r3[1] = r1[2]*r2[0] - r1[0]*r2[2];
	r3[2] = r1[0]*r2[1] - r1[1]*r2[0];

	// --- affinage : on part de la solution homographie ET d'une solution
	// "marqueur de face", et on garde celle qui reprojette le mieux.
	float Ra[3][3], ta[3], Rb[3][3], tb[3];
	for (int k = 0; k < 3; k++) {
		Ra[k][0] = r1[k]; Ra[k][1] = r2[k]; Ra[k][2] = r3[k]; ta[k] = t[k];
	}
	{
		float um = 0, vm = 0, side = 0;
		for (int i = 0; i < 4; i++) {
			um += u[i] * 0.25f; vm += v[i] * 0.25f;
			float du = u[(i+1)&3] - u[i], dv = v[(i+1)&3] - v[i];
			side += sqrtf(du*du + dv*dv) * 0.25f;
		}
		float z = marker_size / side;
		tb[0] = um * z; tb[1] = vm * z; tb[2] = z;
		float Rf[3][3] = { { 1, 0, 0 }, { 0, -1, 0 }, { 0, 0, -1 } };
		for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) Rb[i][j] = Rf[i][j];
	}
	float ea = aruco_pose_refine(Ra, ta, X, Y, u, v);
	float eb = aruco_pose_refine(Rb, tb, X, Y, u, v);
	float (*Rbest)[3] = (ea <= eb) ? Ra : Rb;
	float *tbest = (ea <= eb) ? ta : tb;
	for (int k = 0; k < 3; k++) {
		t[k] = tbest[k];
		r1[k] = Rbest[k][0]; r2[k] = Rbest[k][1]; r3[k] = Rbest[k][2];
	}

	for (int k = 0; k < 3; k++) {
		out.t[k] = t[k];
		out.R[k][0] = r1[k]; out.R[k][1] = r2[k]; out.R[k][2] = r3[k];
	}

	const float RAD2DEG = 57.2957795f;
	out.distance      = sqrtf(t[0]*t[0] + t[1]*t[1] + t[2]*t[2]);
	out.forward       = t[2];
	out.bearing_deg   = atan2f(t[0], t[2]) * RAD2DEG;
	out.elevation_deg = atan2f(-t[1], sqrtf(t[0]*t[0] + t[2]*t[2])) * RAD2DEG;
	// normale du marqueur côté caméra = -r3 ; on la projette dans le plan horizontal (x,z)
	out.yaw_deg       = atan2f(-r3[0], r3[2] < 0 ? -r3[2] : r3[2]) * RAD2DEG;
	return true;
}

// Version "rapide" sans rotation : suffisante si le marqueur est à peu près de face.
// distance ≈ f * taille_réelle / taille_en_pixels
template <typename PT>
void aruco_quick_estimate(const PT pts[4], float marker_size,
                          const CameraIntrinsics &cam,
                          float &distance, float &bearing_deg)
{
	float side = 0, mx = 0;
	for (int i = 0; i < 4; i++) {
		float dx = pts[(i + 1) & 3].x - pts[i].x;
		float dy = pts[(i + 1) & 3].y - pts[i].y;
		side += sqrtf(dx * dx + dy * dy);
		mx += pts[i].x;
	}
	side *= 0.25f;
	mx *= 0.25f;
	float f = 0.5f * (cam.fx + cam.fy);
	distance = f * marker_size / side;
	bearing_deg = atan2f(mx - cam.cx, cam.fx) * 57.2957795f;
}

#endif
