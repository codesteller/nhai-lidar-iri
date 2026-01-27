"""
Depth-based colorization for LiDAR point cloud visualization.

This module provides various color mapping schemes for visualizing depth values
from LiDAR projections onto camera images.
"""

import numpy as np
from typing import Tuple, Optional, Literal
from enum import Enum


class ColorScheme(Enum):
    """Available color schemes for depth visualization."""
    JET = "jet"
    TURBO = "turbo"
    VIRIDIS = "viridis"
    PLASMA = "plasma"
    HOT = "hot"
    RAINBOW = "rainbow"
    DISTANCE = "distance"  # Custom: Blue (near) -> Green -> Red (far)


class DepthColorizer:
    """
    Maps depth values to RGB colors for visualization.
    
    Provides various color schemes to visualize depth information from LiDAR
    projections. Supports automatic depth range detection or manual specification.
    
    Attributes:
        scheme: Color scheme to use
        depth_min: Minimum depth for color mapping
        depth_max: Maximum depth for color mapping
        auto_range: Whether to automatically determine depth range
    """
    
    def __init__(
        self,
        scheme: ColorScheme = ColorScheme.TURBO,
        depth_min: Optional[float] = None,
        depth_max: Optional[float] = None,
        auto_range: bool = True
    ):
        """
        Initialize depth colorizer.
        
        Args:
            scheme: Color scheme to use for visualization
            depth_min: Minimum depth value (meters). If None, auto-detected.
            depth_max: Maximum depth value (meters). If None, auto-detected.
            auto_range: If True, automatically update depth range from data
        
        Example:
            >>> colorizer = DepthColorizer(ColorScheme.TURBO)
            >>> depths = np.array([5.0, 10.0, 15.0, 20.0])
            >>> colors = colorizer.colorize(depths)  # Returns (4, 3) RGB array
        """
        self.scheme = scheme
        self.depth_min = depth_min
        self.depth_max = depth_max
        self.auto_range = auto_range
        
        # Cache for colormap
        self._colormap_cache = None
    
    def colorize(
        self,
        depths: np.ndarray,
        update_range: Optional[bool] = None
    ) -> np.ndarray:
        """
        Convert depth values to RGB colors.
        
        Args:
            depths: (N,) array of depth values in meters
            update_range: Override auto_range for this call
        
        Returns:
            (N, 3) array of RGB colors in range [0, 255] as uint8
        
        Example:
            >>> depths = np.array([1.0, 5.0, 10.0])
            >>> colors = colorizer.colorize(depths)
            >>> print(colors.shape)  # (3, 3)
            >>> print(colors.dtype)  # uint8
        """
        if len(depths) == 0:
            return np.zeros((0, 3), dtype=np.uint8)
        
        # Determine if we should update range
        should_update = update_range if update_range is not None else self.auto_range
        
        # Update depth range if needed
        if should_update or self.depth_min is None or self.depth_max is None:
            self._update_depth_range(depths)
        
        # Normalize depths to [0, 1]
        normalized = self._normalize_depths(depths)
        
        # Map to colors
        colors = self._apply_colormap(normalized)
        
        return colors
    
    def colorize_with_intensity(
        self,
        depths: np.ndarray,
        intensities: np.ndarray,
        intensity_weight: float = 0.3
    ) -> np.ndarray:
        """
        Blend depth colors with intensity values.
        
        Args:
            depths: (N,) array of depth values
            intensities: (N,) array of intensity values (0-255 or 0-1)
            intensity_weight: Weight for intensity blending (0=depth only, 1=intensity only)
        
        Returns:
            (N, 3) array of blended RGB colors
        """
        # Get depth colors
        depth_colors = self.colorize(depths)
        
        # Normalize intensities to [0, 1]
        if intensities.max() > 1.0:
            intensities_norm = intensities / 255.0
        else:
            intensities_norm = intensities
        
        # Convert intensity to grayscale RGB
        intensity_colors = (intensities_norm[:, None] * 255).astype(np.uint8)
        intensity_colors = np.repeat(intensity_colors, 3, axis=1)
        
        # Blend
        blended = (
            (1 - intensity_weight) * depth_colors.astype(np.float32) +
            intensity_weight * intensity_colors.astype(np.float32)
        )
        
        return blended.astype(np.uint8)
    
    def set_depth_range(self, depth_min: float, depth_max: float):
        """
        Manually set the depth range for color mapping.
        
        Args:
            depth_min: Minimum depth in meters
            depth_max: Maximum depth in meters
        
        Raises:
            ValueError: If depth_min >= depth_max
        """
        if depth_min >= depth_max:
            raise ValueError(f"depth_min ({depth_min}) must be < depth_max ({depth_max})")
        
        self.depth_min = depth_min
        self.depth_max = depth_max
    
    def reset_depth_range(self):
        """Reset depth range to auto-detection mode."""
        self.depth_min = None
        self.depth_max = None
    
    def get_depth_range(self) -> Tuple[Optional[float], Optional[float]]:
        """
        Get current depth range.
        
        Returns:
            Tuple of (depth_min, depth_max). May be None if not yet determined.
        """
        return (self.depth_min, self.depth_max)
    
    def _update_depth_range(self, depths: np.ndarray):
        """Update depth range from data."""
        data_min = np.min(depths)
        data_max = np.max(depths)
        
        if self.depth_min is None or data_min < self.depth_min:
            self.depth_min = data_min
        
        if self.depth_max is None or data_max > self.depth_max:
            self.depth_max = data_max
        
        # Ensure we have a valid range
        if self.depth_min == self.depth_max:
            self.depth_max = self.depth_min + 1.0
    
    def _normalize_depths(self, depths: np.ndarray) -> np.ndarray:
        """Normalize depths to [0, 1] range."""
        if self.depth_min is None or self.depth_max is None:
            # Shouldn't happen if _update_depth_range was called
            return np.clip((depths - depths.min()) / (depths.max() - depths.min() + 1e-6), 0, 1)
        
        # Normalize to [0, 1]
        normalized = (depths - self.depth_min) / (self.depth_max - self.depth_min + 1e-6)
        
        # Clip to valid range
        return np.clip(normalized, 0, 1)
    
    def _apply_colormap(self, normalized: np.ndarray) -> np.ndarray:
        """
        Apply color scheme to normalized values.
        
        Args:
            normalized: (N,) array of values in [0, 1]
        
        Returns:
            (N, 3) array of RGB colors [0, 255]
        """
        if self.scheme == ColorScheme.JET:
            return self._jet_colormap(normalized)
        elif self.scheme == ColorScheme.TURBO:
            return self._turbo_colormap(normalized)
        elif self.scheme == ColorScheme.VIRIDIS:
            return self._viridis_colormap(normalized)
        elif self.scheme == ColorScheme.PLASMA:
            return self._plasma_colormap(normalized)
        elif self.scheme == ColorScheme.HOT:
            return self._hot_colormap(normalized)
        elif self.scheme == ColorScheme.RAINBOW:
            return self._rainbow_colormap(normalized)
        elif self.scheme == ColorScheme.DISTANCE:
            return self._distance_colormap(normalized)
        else:
            # Default to turbo
            return self._turbo_colormap(normalized)
    
    def _jet_colormap(self, values: np.ndarray) -> np.ndarray:
        """Classic Jet colormap: blue -> cyan -> green -> yellow -> red."""
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        # Blue to cyan (0.0 - 0.25)
        mask = values < 0.25
        colors[mask, 2] = 255
        colors[mask, 1] = (values[mask] * 4 * 255).astype(np.uint8)
        
        # Cyan to green (0.25 - 0.5)
        mask = (values >= 0.25) & (values < 0.5)
        colors[mask, 1] = 255
        colors[mask, 2] = ((0.5 - values[mask]) * 4 * 255).astype(np.uint8)
        
        # Green to yellow (0.5 - 0.75)
        mask = (values >= 0.5) & (values < 0.75)
        colors[mask, 1] = 255
        colors[mask, 0] = ((values[mask] - 0.5) * 4 * 255).astype(np.uint8)
        
        # Yellow to red (0.75 - 1.0)
        mask = values >= 0.75
        colors[mask, 0] = 255
        colors[mask, 1] = ((1.0 - values[mask]) * 4 * 255).astype(np.uint8)
        
        return colors
    
    def _turbo_colormap(self, values: np.ndarray) -> np.ndarray:
        """Turbo colormap - perceptually uniform, designed by Google."""
        # Simplified turbo approximation
        # Full implementation would use lookup table
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        # Blue region (0.0 - 0.3)
        mask = values < 0.3
        t = values[mask] / 0.3
        colors[mask, 0] = (t * 100).astype(np.uint8)
        colors[mask, 1] = (t * 180).astype(np.uint8)
        colors[mask, 2] = (200 + t * 55).astype(np.uint8)
        
        # Green region (0.3 - 0.6)
        mask = (values >= 0.3) & (values < 0.6)
        t = (values[mask] - 0.3) / 0.3
        colors[mask, 0] = (100 + t * 100).astype(np.uint8)
        colors[mask, 1] = (180 + t * 75).astype(np.uint8)
        colors[mask, 2] = (255 - t * 200).astype(np.uint8)
        
        # Red region (0.6 - 1.0)
        mask = values >= 0.6
        t = (values[mask] - 0.6) / 0.4
        colors[mask, 0] = (200 + t * 55).astype(np.uint8)
        colors[mask, 1] = (255 - t * 200).astype(np.uint8)
        colors[mask, 2] = (55 - t * 55).astype(np.uint8)
        
        return colors
    
    def _viridis_colormap(self, values: np.ndarray) -> np.ndarray:
        """Viridis colormap - perceptually uniform, good for scientific viz."""
        # Simplified approximation
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        colors[:, 0] = (68 + values * 185).astype(np.uint8)  # Purple to yellow (R)
        colors[:, 1] = (1 + values * 210).astype(np.uint8)   # Dark to bright (G)
        colors[:, 2] = (84 - values * 50).astype(np.uint8)   # Purple to yellow (B)
        
        return colors
    
    def _plasma_colormap(self, values: np.ndarray) -> np.ndarray:
        """Plasma colormap - purple to pink to yellow."""
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        colors[:, 0] = (13 + values * 227).astype(np.uint8)   # Purple to yellow
        colors[:, 1] = (8 + values * 207).astype(np.uint8)    # Dark to bright
        colors[:, 2] = (135 - values * 125).astype(np.uint8)  # Purple to yellow
        
        return colors
    
    def _hot_colormap(self, values: np.ndarray) -> np.ndarray:
        """Hot colormap - black to red to yellow to white."""
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        # Black to red
        mask = values < 0.33
        colors[mask, 0] = (values[mask] / 0.33 * 255).astype(np.uint8)
        
        # Red to yellow
        mask = (values >= 0.33) & (values < 0.66)
        colors[mask, 0] = 255
        colors[mask, 1] = ((values[mask] - 0.33) / 0.33 * 255).astype(np.uint8)
        
        # Yellow to white
        mask = values >= 0.66
        colors[mask, 0] = 255
        colors[mask, 1] = 255
        colors[mask, 2] = ((values[mask] - 0.66) / 0.34 * 255).astype(np.uint8)
        
        return colors
    
    def _rainbow_colormap(self, values: np.ndarray) -> np.ndarray:
        """Rainbow colormap using HSV color space."""
        # Convert value to hue (0-360 degrees)
        hue = (1.0 - values) * 270  # Blue to red
        
        # Simple HSV to RGB conversion (S=1, V=1)
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        h = hue / 60
        x = (1 - np.abs(h % 2 - 1)) * 255
        
        for i in range(len(values)):
            hi = int(h[i])
            xi = int(x[i])
            
            if hi == 0:
                colors[i] = [255, xi, 0]
            elif hi == 1:
                colors[i] = [xi, 255, 0]
            elif hi == 2:
                colors[i] = [0, 255, xi]
            elif hi == 3:
                colors[i] = [0, xi, 255]
            elif hi == 4:
                colors[i] = [xi, 0, 255]
            else:
                colors[i] = [255, 0, xi]
        
        return colors
    
    def _distance_colormap(self, values: np.ndarray) -> np.ndarray:
        """Custom distance colormap: Blue (near) -> Green -> Red (far)."""
        colors = np.zeros((len(values), 3), dtype=np.uint8)
        
        # Blue to green (0.0 - 0.5)
        mask = values < 0.5
        t = values[mask] * 2
        colors[mask, 0] = 0
        colors[mask, 1] = (t * 255).astype(np.uint8)
        colors[mask, 2] = ((1 - t) * 255).astype(np.uint8)
        
        # Green to red (0.5 - 1.0)
        mask = values >= 0.5
        t = (values[mask] - 0.5) * 2
        colors[mask, 0] = (t * 255).astype(np.uint8)
        colors[mask, 1] = ((1 - t) * 255).astype(np.uint8)
        colors[mask, 2] = 0
        
        return colors
