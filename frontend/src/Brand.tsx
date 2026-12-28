/** StepForge-ROS2 mark: concentric shaft/bore datum reticle with kinematic axis crosshairs. */
export function Mark({ size = 24 }: { size?: number }) {
  return (
    <svg width={size} height={size} viewBox="0 0 32 32" fill="none" stroke="currentColor" aria-hidden="true">
      <circle cx="16" cy="16" r="10.5" strokeWidth="2.5" />
      <circle cx="16" cy="16" r="5.2" strokeWidth="1.7" />
      <path d="M0 16h11M14 16h4M21 16h11M16 0v11M16 14v4M16 21v11" strokeWidth="1.4" />
    </svg>
  );
}
