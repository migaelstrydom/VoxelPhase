//! What hangs together: corners joined in pairs, sorted into pieces.

/// Which corners hang together: a forest, each tree one piece.
pub struct Together {
    /// Each corner's parent in its tree; a root is its own.
    parent: Vec<usize>,
}

impl Together {
    /// `corners` corners, each a piece by itself.
    pub fn new(corners: usize) -> Self {
        Self {
            parent: (0..corners).collect(),
        }
    }

    /// The piece `corner` is of, named by one of its corners.
    pub fn piece(&mut self, mut corner: usize) -> usize {
        while self.parent[corner] != corner {
            self.parent[corner] = self.parent[self.parent[corner]];
            corner = self.parent[corner];
        }
        corner
    }

    /// Makes the pieces `a` and `b` are of one.
    pub fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.piece(a), self.piece(b));
        self.parent[a] = b;
    }
}
