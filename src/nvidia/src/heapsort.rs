/// In-place ordering without allocation or recursive stack use.
pub fn heapsort_by_key<T, K: Ord>(items: &mut [T], key: impl Fn(&T) -> K) {
    let n = items.len();
    let sift_down = |a: &mut [T], mut root: usize, end: usize| loop {
        let left = root * 2 + 1;
        if left >= end {
            break;
        }
        let mut largest = root;
        if key(&a[left]) > key(&a[largest]) {
            largest = left;
        }
        let right = left + 1;
        if right < end && key(&a[right]) > key(&a[largest]) {
            largest = right;
        }
        if largest == root {
            break;
        }
        a.swap(root, largest);
        root = largest;
    };
    let mut start = n / 2;
    while start > 0 {
        start -= 1;
        sift_down(items, start, n);
    }
    let mut end = n;
    while end > 1 {
        end -= 1;
        items.swap(0, end);
        sift_down(items, 0, end);
    }
}
