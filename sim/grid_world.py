"""
M10 ধাপ ১: GridWorld — রোবটের 2D "মানচিত্র"।

মানচিত্রটা একটা গ্রিড (ছক কাগজের মতো)। প্রতিটা ঘর (cell) হয় ফাঁকা (0)
নয়তো বাধা/obstacle (1)। প্রতিটা ঘরকে আমরা (row, col) দিয়ে চিনি।
"""


class GridWorld:
    def __init__(self, rows, cols):
        if rows <= 0 or cols <= 0:
            raise ValueError("rows আর cols অবশ্যই 0-এর চেয়ে বড় হতে হবে")
        self.rows = rows
        self.cols = cols
        # শুরুতে সব ঘর ফাঁকা (0)
        self.cells = [[0 for _ in range(cols)] for _ in range(rows)]

    def copy(self):
        other = GridWorld(self.rows, self.cols)
        other.cells = [row[:] for row in self.cells]
        return other

    def in_bounds(self, cell):
        """ঘরটা কি মানচিত্রের ভেতরে?"""
        r, c = cell
        return 0 <= r < self.rows and 0 <= c < self.cols

    def add_obstacle(self, cell):
        """একটা ঘরে বাধা বসাও।"""
        if not self.in_bounds(cell):
            raise ValueError(f"{cell} মানচিত্রের বাইরে")
        r, c = cell
        self.cells[r][c] = 1

    def is_free(self, cell):
        """ঘরটা ভেতরে এবং ফাঁকা হলে True।"""
        if not self.in_bounds(cell):
            return False
        r, c = cell
        return self.cells[r][c] == 0

    def neighbors(self, cell):
        """উপর, নিচ, বাম, ডান — এই ৪ দিকের যেসব ঘরে রোবট যেতে পারে।"""
        r, c = cell
        candidates = [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]
        return [n for n in candidates if self.is_free(n)]

    def __str__(self):
        """টার্মিনালে মানচিত্র দেখানো: '.' = ফাঁকা, '#' = বাধা।"""
        return "\n".join(
            "".join("#" if v else "." for v in row) for row in self.cells
        )


if __name__ == "__main__":
    world = GridWorld(5, 8)
    for cell in [(1, 3), (2, 3), (3, 3)]:
        world.add_obstacle(cell)
    print(world)
    print("(2, 2)-এর প্রতিবেশী:", world.neighbors((2, 2)))
