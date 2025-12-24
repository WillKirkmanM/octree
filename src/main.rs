use std::fmt::Debug;

// 1. Define a Point in 3D space
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    pub x: f32,
    pub y: f32,
    pub z: f32,
}

// 2. Define a Bounding Box (AABB)
#[derive(Clone, Copy, Debug)]
pub struct AABB {
    pub center: Point,
    pub half_dimension: f32,
}

impl AABB {
    fn contains(&self, point: Point) -> bool {
        point.x >= self.center.x - self.half_dimension &&
        point.x <= self.center.x + self.half_dimension &&
        point.y >= self.center.y - self.half_dimension &&
        point.y <= self.center.y + self.half_dimension &&
        point.z >= self.center.z - self.half_dimension &&
        point.z <= self.center.z + self.half_dimension
    }

    fn intersects(&self, other: &AABB) -> bool {
        (self.center.x - other.center.x).abs() <= (self.half_dimension + other.half_dimension) &&
        (self.center.y - other.center.y).abs() <= (self.half_dimension + other.half_dimension) &&
        (self.center.z - other.center.z).abs() <= (self.half_dimension + other.half_dimension)
    }

    // Determine which octant (0-7) a point belongs to
    fn get_octant_index(&self, point: Point) -> usize {
        let mut index = 0;
        if point.x >= self.center.x { index |= 1; }
        if point.y >= self.center.y { index |= 2; }
        if point.z >= self.center.z { index |= 4; }
        index
    }

    // Create a new AABB for a specific child octant
    fn get_sub_aabb(&self, octant_index: usize) -> AABB {
        let offset = self.half_dimension / 2.0;
        let x = if (octant_index & 1) != 0 { self.center.x + offset } else { self.center.x - offset };
        let y = if (octant_index & 2) != 0 { self.center.y + offset } else { self.center.y - offset };
        let z = if (octant_index & 4) != 0 { self.center.z + offset } else { self.center.z - offset };

        AABB {
            center: Point { x, y, z },
            half_dimension: offset,
        }
    }
}

// 3. The Node Enum
// We treat data as generic T, but it must include a Point for positioning.
#[derive(Debug)]
enum Node<T> {
    // Leaf: Holds a list of (Point, Data)
    Leaf(Vec<(Point, T)>), 
    // Internal: Holds 8 children, each is an Option<Box<Node>>
    Internal(Box<[Option<Node<T>>; 8]>),
}

// 4. The Octree Struct
pub struct Octree<T> {
    root: Node<T>,
    boundary: AABB,
    capacity: usize, // Max items per leaf before splitting
}

impl<T> Octree<T> {
    pub fn new(boundary: AABB, capacity: usize) -> Self {
        Octree {
            root: Node::Leaf(Vec::new()),
            boundary,
            capacity,
        }
    }

    pub fn insert(&mut self, point: Point, data: T) -> bool {
        if !self.boundary.contains(point) {
            return false;
        }
        self.root.insert(&self.boundary, point, data, self.capacity);
        true
    }

    pub fn query(&self, range: &AABB) -> Vec<&T> {
        let mut results = Vec::new();
        self.root.query(&self.boundary, range, &mut results);
        results
    }
}

impl<T> Node<T> {
    fn insert(&mut self, boundary: &AABB, point: Point, data: T, capacity: usize) {
        match self {
            Node::Leaf(points) => {
                // If we are a leaf and have space, just add it
                if points.len() < capacity {
                    points.push((point, data));
                } else {
                    // Split the leaf into an internal node
                    let mut points_to_redistribute = std::mem::take(points);
                    points_to_redistribute.push((point, data));

                    // Create 8 empty children
                    // We use a neat trick to initialise an array of non-Copy types (Option)
                    const NONE: Option<Node<()>> = None; 
                    // Note: In real code, constructing [None; 8] for generics is slightly tricky.
                    // We can use a vector and convert or a macro. Here is a manual construction for clarity:
                    let children = Box::new([
                        None, None, None, None, None, None, None, None
                    ]);

                    *self = Node::Internal(children);

                    // Re-insert old points and the new point into the new Internal structure
                    for (p, d) in points_to_redistribute {
                        self.insert(boundary, p, d, capacity);
                    }
                }
            }
            Node::Internal(children) => {
                let index = boundary.get_octant_index(point);
                let sub_boundary = boundary.get_sub_aabb(index);

                // If the child is None, create a generic Leaf there
                if children[index].is_none() {
                    children[index] = Some(Node::Leaf(Vec::new()));
                }

                // Recursively insert
                if let Some(child) = &mut children[index] {
                    child.insert(&sub_boundary, point, data, capacity);
                }
            }
        }
    }

    fn query<'a>(&'a self, boundary: &AABB, range: &AABB, results: &mut Vec<&'a T>) {
        if !boundary.intersects(range) {
            return;
        }

        match self {
            Node::Leaf(points) => {
                for (point, data) in points {
                    if range.contains(*point) {
                        results.push(data);
                    }
                }
            }
            Node::Internal(children) => {
                for (i, child_opt) in children.iter().enumerate() {
                    if let Some(child) = child_opt {
                        let sub_boundary = boundary.get_sub_aabb(i);
                        child.query(&sub_boundary, range, results);
                    }
                }
            }
        }
    }
}

// Example Usage
fn main() {
    let boundary = AABB {
        center: Point { x: 0.0, y: 0.0, z: 0.0 },
        half_dimension: 10.0,
    };

    // Capacity 2: Leaves will split after holding 2 items
    let mut tree = Octree::new(boundary, 2);

    tree.insert(Point { x: 1.0, y: 1.0, z: 1.0 }, "Point A");
    tree.insert(Point { x: 2.0, y: 2.0, z: 2.0 }, "Point B");
    tree.insert(Point { x: 6.0, y: 6.0, z: 6.0 }, "Point C"); // This should trigger a split

    let search_range = AABB {
        center: Point { x: 0.0, y: 0.0, z: 0.0 },
        half_dimension: 3.0,
    };

    let found = tree.query(&search_range);
    println!("Found {} items in range:", found.len());
    for item in found {
        println!("- {}", item);
    }
}