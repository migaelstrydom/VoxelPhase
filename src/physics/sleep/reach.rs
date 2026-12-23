//! How far through a pile a moving body keeps others awake.
//!
//! A piece of a shallow pile stands on the ground through a contact or two,
//! and one moving some way off along the pile does not disturb it. So a
//! mover keeps awake what is near it, and what holds that up down to the
//! ground; the rest sleeps, as solid as the ground to whoever leans on it.
//!
//! A tall stack is not like that: a push anywhere shifts the balance of all of
//! it. So it sleeps and wakes whole.

use std::collections::VecDeque;

use rustc_hash::{FxHashMap, FxHashSet};

use crate::physics::handle::RigidBodyHandle;

use super::links::ContactLinks;

/// How far a moving body's disturbance is taken to go.
#[derive(Debug, Clone, Copy)]
pub struct Reach {
    /// How many contacts away from it a moving body keeps others awake.
    pub links: u32,
    /// How many contacts above the ground a body may be before what it stands
    /// on, down to the ground, counts as a tall stack.
    pub tall: u32,
}

impl Default for Reach {
    fn default() -> Self {
        Self { links: 2, tall: 5 }
    }
}

impl Reach {
    /// The bodies that may not sleep: those within reach of one of `moving`,
    /// and every body of a tall stack one of `restless` is in. `restless` are
    /// the awake bodies not yet ready to sleep, moving or not.
    pub fn kept_awake(
        &self,
        moving: &[RigidBodyHandle],
        restless: &[RigidBodyHandle],
        links: &ContactLinks,
    ) -> FxHashSet<RigidBodyHandle> {
        let stacks = self.tall_stacks(restless, links);
        // How many links on from each body reached may still be.
        let mut reached: FxHashMap<RigidBodyHandle, u32> = FxHashMap::default();
        let mut queue = VecDeque::new();
        for &body in moving {
            reached.insert(body, self.links);
            queue.push_back(body);
        }
        for stack in &stacks.members {
            if stack.iter().any(|body| restless.contains(body)) {
                for &body in stack {
                    reached.entry(body).or_insert(0);
                }
            }
        }
        while let Some(body) = queue.pop_front() {
            let left = reached[&body];
            let mut reach = |next: RigidBodyHandle, passed: u32| {
                if reached.get(&next).is_none_or(|&had| had < passed) {
                    reached.insert(next, passed);
                    queue.push_back(next);
                }
            };
            for link in links.of(body) {
                if left > 0 {
                    reach(link.to, left - 1);
                } else if link.holds {
                    reach(link.to, 0);
                }
            }
            for &fellow in stacks.of(body) {
                reach(fellow, 0);
            }
        }
        reached.into_keys().collect()
    }

    /// The tall stacks of the piles `from` are in.
    fn tall_stacks(&self, from: &[RigidBodyHandle], links: &ContactLinks) -> Stacks {
        let mut stacks = Stacks::default();
        for pile in links.piles_of(from.iter().copied()) {
            // No body of a pile this small is that high.
            if pile.len() <= self.tall as usize {
                continue;
            }
            let height = heights(&pile, links);
            let tall = pile
                .iter()
                .copied()
                .filter(|body| height.get(body).is_some_and(|&h| h > self.tall));
            for body in tall {
                stacks.add_under(body, &height, self.tall, links);
            }
        }
        stacks
    }
}

/// How many contacts each body of `pile` is from the ground, by the shortest
/// way: 1 for one that stands on it. None for one no contacts join to it.
fn heights(pile: &[RigidBodyHandle], links: &ContactLinks) -> FxHashMap<RigidBodyHandle, u32> {
    let mut height = FxHashMap::default();
    let mut queue = VecDeque::new();
    for &body in pile.iter().filter(|body| links.is_on_ground(**body)) {
        height.insert(body, 1);
        queue.push_back(body);
    }
    while let Some(body) = queue.pop_front() {
        let above = height[&body] + 1;
        for link in links.of(body) {
            height.entry(link.to).or_insert_with(|| {
                queue.push_back(link.to);
                above
            });
        }
    }
    height
}

/// Groups of bodies that sleep and wake whole.
#[derive(Default)]
struct Stacks {
    members: Vec<Vec<RigidBodyHandle>>,
    /// Which of `members` each body is in.
    stack_of: FxHashMap<RigidBodyHandle, usize>,
}

impl Stacks {
    fn of(&self, body: RigidBodyHandle) -> &[RigidBodyHandle] {
        self.stack_of
            .get(&body)
            .map_or(&[], |&stack| &self.members[stack])
    }

    fn add(&mut self, members: Vec<RigidBodyHandle>) {
        let index = self.members.len();
        self.stack_of
            .extend(members.iter().map(|&body| (body, index)));
        self.members.push(members);
    }

    /// Adds the stack `top` is in, unless it has been: the tall bodies it is
    /// joined to through one another, and all that holds any of those up.
    fn add_under(
        &mut self,
        top: RigidBodyHandle,
        height: &FxHashMap<RigidBodyHandle, u32>,
        tall: u32,
        links: &ContactLinks,
    ) {
        if self.stack_of.contains_key(&top) {
            return;
        }
        let is_tall = |body: RigidBodyHandle| height.get(&body).is_some_and(|&h| h > tall);
        let mut stack = vec![top];
        let mut seen: FxHashSet<_> = stack.iter().copied().collect();
        let mut next = 0;
        while next < stack.len() {
            let body = stack[next];
            for link in links.of(body) {
                if (link.holds || is_tall(link.to)) && seen.insert(link.to) {
                    stack.push(link.to);
                }
            }
            next += 1;
        }
        // Two tall tops may stand on the same bodies: one stack.
        let shared = stack
            .iter()
            .find_map(|body| self.stack_of.get(body))
            .copied();
        match shared {
            None => self.add(stack),
            Some(index) => {
                for body in stack {
                    if !self.stack_of.contains_key(&body) {
                        self.stack_of.insert(body, index);
                        self.members[index].push(body);
                    }
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use generational_arena::Arena;
    use nalgebra::Vector3;

    use crate::physics::body::RigidBody;
    use crate::physics::sleep::links::testing::{bodies, on_ground, touching};

    use super::*;

    fn links(
        bodies: &Arena<RigidBody>,
        handles: &[RigidBodyHandle],
        manifolds: &[crate::physics::pipeline::pair::PairManifold],
    ) -> ContactLinks {
        let mut links = ContactLinks::default();
        links.refresh(handles, manifolds, bodies, Vector3::y());
        links
    }

    /// Along a row standing on the ground, only the mover's neighbours are
    /// kept awake.
    #[test]
    fn a_mover_leaves_the_far_end_of_a_row_alone() {
        let (world, row) = bodies(10);
        let mut contacts: Vec<_> = row.iter().map(|&b| on_ground(b)).collect();
        contacts.extend(row.windows(2).map(|w| touching(w[0], w[1], Vector3::x())));
        let links = links(&world, &row, &contacts);

        let awake = Reach::default().kept_awake(&row[..1], &row[..1], &links);
        assert_eq!(awake, row[..3].iter().copied().collect());
    }

    /// What holds up a body within reach is kept awake too, down to the
    /// ground, however many links away it is.
    #[test]
    fn supports_are_reached_down_to_the_ground() {
        let (world, stack) = bodies(5);
        let mut contacts = vec![on_ground(stack[0])];
        contacts.extend(stack.windows(2).map(|w| touching(w[0], w[1], Vector3::y())));
        let links = links(&world, &stack, &contacts);

        let from_top = Reach::default().kept_awake(&stack[4..], &stack[4..], &links);
        assert_eq!(from_top.len(), 5);
        let from_foot = Reach::default().kept_awake(&stack[..1], &stack[..1], &links);
        assert_eq!(from_foot, stack[..3].iter().copied().collect());
    }

    /// A tall stack is awake whole while any of it is, and a row it stands
    /// beside is not drawn into it.
    #[test]
    fn a_tall_stack_wakes_whole_and_its_neighbours_do_not() {
        let (world, all) = bodies(16);
        let (tower, row) = all.split_at(8);
        let mut contacts = vec![on_ground(tower[0])];
        contacts.extend(tower.windows(2).map(|w| touching(w[0], w[1], Vector3::y())));
        contacts.extend(row.iter().map(|&b| on_ground(b)));
        contacts.push(touching(tower[0], row[0], Vector3::x()));
        contacts.extend(row.windows(2).map(|w| touching(w[0], w[1], Vector3::x())));
        let links = links(&world, &all, &contacts);

        let awake = Reach::default().kept_awake(&tower[..1], &tower[..1], &links);
        assert!(tower.iter().all(|body| awake.contains(body)));
        assert!(row[2..].iter().all(|body| !awake.contains(body)));

        // One of it still but not yet ready to sleep holds the rest up.
        let awake = Reach::default().kept_awake(&[], &tower[3..4], &links);
        assert_eq!(awake, tower.iter().copied().collect());
    }
}
