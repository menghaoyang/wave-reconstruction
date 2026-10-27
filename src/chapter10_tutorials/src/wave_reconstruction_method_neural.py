import numpy as np

try:
	import torch
	import torch.nn as nn
	import torch.optim as optim
	_HAS_TORCH = True
except Exception:
	_HAS_TORCH = False


def _normalize_xy(x: np.ndarray, y: np.ndarray, xmin: float, xmax: float, ymin: float, ymax: float) -> np.ndarray:
	dx = max(float(xmax - xmin), 1e-6)
	dy = max(float(ymax - ymin), 1e-6)
	nx = ((x - xmin) / dx) * 2.0 - 1.0
	ny = ((y - ymin) / dy) * 2.0 - 1.0
	return np.stack([nx, ny], axis=1).astype(np.float32)


class _TinyMLP:
	def __init__(self, in_dim: int, hidden_dim: int, hidden_layers: int, rng: np.random.Generator):
		hidden_layers = max(1, hidden_layers)
		dims = [in_dim] + [hidden_dim] * hidden_layers + [1]
		self.weights = []
		self.biases = []
		for i in range(len(dims) - 1):
			limit = np.sqrt(6.0 / (dims[i] + dims[i + 1]))
			w = rng.uniform(-limit, limit, size=(dims[i], dims[i + 1])).astype(np.float32)
			b = np.zeros(dims[i + 1], dtype=np.float32)
			self.weights.append(w)
			self.biases.append(b)

	def forward_with_cache(self, x: np.ndarray):
		h_values = [x]
		z_values = []
		h = x
		for idx in range(len(self.weights) - 1):
			z = h @ self.weights[idx] + self.biases[idx]
			z_values.append(z)
			h = np.tanh(z)
			h_values.append(h)
		out = h @ self.weights[-1] + self.biases[-1]
		return out, h_values, z_values

	def predict(self, x: np.ndarray) -> np.ndarray:
		h = x
		for idx in range(len(self.weights) - 1):
			h = np.tanh(h @ self.weights[idx] + self.biases[idx])
		out = h @ self.weights[-1] + self.biases[-1]
		return out.ravel()


def _train_mlp(
	model: _TinyMLP,
	coords: np.ndarray,
	targets: np.ndarray,
	epochs: int,
	batch_size: int,
	lr: float,
	l2: float,
	rng: np.random.Generator,
) -> None:
	n = coords.shape[0]
	if n == 0:
		return
	batch_size = max(32, min(int(batch_size), n))
	lr = float(max(lr, 1e-5))
	l2 = max(float(l2), 0.0)
	for _ in range(max(1, int(epochs))):
		perm = rng.permutation(n)
		coords_shuff = coords[perm]
		targets_shuff = targets[perm]
		for start in range(0, n, batch_size):
			xb = coords_shuff[start:start + batch_size]
			yb = targets_shuff[start:start + batch_size][:, None]
			out, h_vals, z_vals = model.forward_with_cache(xb)
			delta = (2.0 / xb.shape[0]) * (out - yb)
			grads_w = [np.zeros_like(w) for w in model.weights]
			grads_b = [np.zeros_like(b) for b in model.biases]
			grads_w[-1] = h_vals[-1].T @ delta + l2 * model.weights[-1]
			grads_b[-1] = delta.sum(axis=0)
			back = delta
			for layer in reversed(range(len(model.weights) - 1)):
				deriv = 1.0 - np.tanh(z_vals[layer]) ** 2
				back = (back @ model.weights[layer + 1].T) * deriv
				grads_w[layer] = h_vals[layer].T @ back + l2 * model.weights[layer]
				grads_b[layer] = back.sum(axis=0)
			for layer in range(len(model.weights)):
				model.weights[layer] -= lr * grads_w[layer]
				model.biases[layer] -= lr * grads_b[layer]


def reconstruct_surface(
	x: np.ndarray,
	y: np.ndarray,
	z: np.ndarray,
	x_centers: np.ndarray,
	y_centers: np.ndarray,
	train_points: int,
	hidden: int,
	layers: int,
	epochs: int,
	batch: int,
	lr: float,
	l2: float,
) -> np.ndarray:
	grid_x, grid_y = np.meshgrid(x_centers, y_centers, indexing="ij")
	if x.size == 0:
		return np.zeros_like(grid_x, dtype=np.float32)
	xmin, xmax = float(np.min(x_centers)), float(np.max(x_centers))
	ymin, ymax = float(np.min(y_centers)), float(np.max(y_centers))
	coords = _normalize_xy(x, y, xmin, xmax, ymin, ymax)
	targets = z.astype(np.float32)
	rng = np.random.default_rng(0)
	max_pts = max(256, int(train_points))
	if coords.shape[0] > max_pts:
		idx = rng.choice(coords.shape[0], size=max_pts, replace=False)
		coords = coords[idx]
		targets = targets[idx]
	if _HAS_TORCH:
		device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
		X_train = torch.from_numpy(coords).float().to(device)
		y_train = torch.from_numpy(targets).float().unsqueeze(1).to(device)
		mods = []
		in_dim = 2
		hidden_dim = max(8, int(hidden))
		for _ in range(max(1, int(layers))):
			mods.append(nn.Linear(in_dim, hidden_dim))
			mods.append(nn.Tanh())
			in_dim = hidden_dim
		mods.append(nn.Linear(in_dim, 1))
		model = nn.Sequential(*mods).to(device)
		opt = optim.Adam(model.parameters(), lr=float(max(lr, 1e-5)), weight_decay=float(max(l2, 0.0)))
		loss_fn = nn.MSELoss()
		bs = max(32, int(batch))
		n = X_train.shape[0]
		model.train()
		for _ in range(max(1, int(epochs))):
			perm = torch.randperm(n, device=device)
			Xs = X_train[perm]
			ys = y_train[perm]
			for i in range(0, n, bs):
				xb = Xs[i:i + bs]
				yb = ys[i:i + bs]
				opt.zero_grad()
				pred = model(xb)
				loss = loss_fn(pred, yb)
				loss.backward()
				opt.step()
		grid_coords = _normalize_xy(grid_x.ravel(), grid_y.ravel(), xmin, xmax, ymin, ymax)
		Xg = torch.from_numpy(grid_coords).float().to(device)
		model.eval()
		with torch.no_grad():
			pred = model(Xg).cpu().numpy().reshape(grid_x.shape)
		return pred.astype(np.float32)
	model_np = _TinyMLP(2, max(8, int(hidden)), max(1, int(layers)), rng)
	_train_mlp(
		model_np,
		coords,
		targets,
		epochs=max(1, int(epochs)),
		batch_size=max(32, int(batch)),
		lr=float(max(lr, 1e-5)),
		l2=float(max(l2, 0.0)),
		rng=rng,
	)
	grid_coords = _normalize_xy(grid_x.ravel(), grid_y.ravel(), xmin, xmax, ymin, ymax)
	preds = model_np.predict(grid_coords)
	return preds.reshape(grid_x.shape).astype(np.float32)
