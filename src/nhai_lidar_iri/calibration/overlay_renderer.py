"""
Overlay rendering for LiDAR-Camera fusion visualization.

This module provides functionality to render colored LiDAR points onto camera images,
creating overlay visualizations for debugging and analysis.
"""

import numpy as np
from typing import Optional, Tuple, Literal
from dataclasses import dataclass

from .lidar_projector import ProjectedPoints
from .depth_colorizer import DepthColorizer, ColorScheme


@dataclass
class OverlayConfig:
    """
    Configuration for overlay rendering.
    
    Attributes:
        point_size: Radius of rendered points in pixels
        alpha: Transparency of overlay (0.0=transparent, 1.0=opaque)
        color_scheme: Depth colorization scheme
        blend_mode: How to blend points with image ('alpha', 'additive', 'replace')
        show_depth_bar: Whether to render a depth scale bar
    """
    point_size: int = 2
    alpha: float = 0.7
    color_scheme: ColorScheme = ColorScheme.TURBO
    blend_mode: Literal['alpha', 'additive', 'replace'] = 'alpha'
    show_depth_bar: bool = False


class OverlayRenderer:
    """
    Renders LiDAR point overlays on camera images.
    
    This class combines projected LiDAR points with camera images to create
    visualization overlays. Supports various rendering modes and colorization schemes.
    
    Attributes:
        config: Overlay rendering configuration
        colorizer: Depth-to-color mapper
    """
    
    def __init__(
        self,
        config: Optional[OverlayConfig] = None,
        colorizer: Optional[DepthColorizer] = None
    ):
        """
        Initialize overlay renderer.
        
        Args:
            config: Rendering configuration. If None, uses defaults.
            colorizer: Depth colorizer. If None, creates with config's color_scheme.
        
        Example:
            >>> config = OverlayConfig(point_size=3, alpha=0.8)
            >>> renderer = OverlayRenderer(config)
            >>> overlay = renderer.render(image, projected_points, depths)
        """
        self.config = config if config is not None else OverlayConfig()
        
        if colorizer is None:
            self.colorizer = DepthColorizer(scheme=self.config.color_scheme)
        else:
            self.colorizer = colorizer
    
    def render(
        self,
        image: np.ndarray,
        projected_points: ProjectedPoints,
        copy_image: bool = True
    ) -> np.ndarray:
        """
        Render LiDAR overlay on camera image.
        
        Args:
            image: (H, W, 3) camera image as uint8 RGB
            projected_points: Projected LiDAR points with depths
            copy_image: If True, copy image before rendering. If False, modifies in-place.
        
        Returns:
            (H, W, 3) image with LiDAR overlay as uint8 RGB
        
        Raises:
            ValueError: If image shape is invalid or doesn't match projection
        
        Example:
            >>> image = np.zeros((480, 640, 3), dtype=np.uint8)
            >>> result = renderer.render(image, projected_points)
        """
        # Validate image
        if image.ndim != 3 or image.shape[2] != 3:
            raise ValueError(f"Expected RGB image with shape (H, W, 3), got {image.shape}")
        
        # Copy if requested
        if copy_image:
            output = image.copy()
        else:
            output = image
        
        # Get valid points and depths
        pixels = projected_points.valid_pixels
        depths = projected_points.valid_depths
        
        if len(pixels) == 0:
            return output  # No points to render
        
        # Colorize depths
        colors = self.colorizer.colorize(depths)
        
        # Render points
        output = self._render_points(output, pixels, colors)
        
        # Optionally add depth scale bar
        if self.config.show_depth_bar:
            output = self._add_depth_bar(output)
        
        return output
    
    def render_with_intensities(
        self,
        image: np.ndarray,
        projected_points: ProjectedPoints,
        intensities: np.ndarray,
        intensity_weight: float = 0.3,
        copy_image: bool = True
    ) -> np.ndarray:
        """
        Render overlay with intensity-modulated colors.
        
        Args:
            image: (H, W, 3) camera image
            projected_points: Projected points
            intensities: (N,) intensity values for valid points
            intensity_weight: Blending weight (0=depth only, 1=intensity only)
            copy_image: Whether to copy image
        
        Returns:
            (H, W, 3) image with intensity-modulated overlay
        """
        if copy_image:
            output = image.copy()
        else:
            output = image
        
        pixels = projected_points.valid_pixels
        depths = projected_points.valid_depths
        
        if len(pixels) == 0:
            return output
        
        # Verify intensity array size
        if len(intensities) != len(pixels):
            raise ValueError(
                f"Intensity array size {len(intensities)} must match "
                f"valid points {len(pixels)}"
            )
        
        # Colorize with intensity blending
        colors = self.colorizer.colorize_with_intensity(
            depths, intensities, intensity_weight
        )
        
        # Render
        output = self._render_points(output, pixels, colors)
        
        if self.config.show_depth_bar:
            output = self._add_depth_bar(output)
        
        return output
    
    def render_batch(
        self,
        images: list,
        projected_points_list: list,
        copy_images: bool = True
    ) -> list:
        """
        Render overlays on multiple images.
        
        Args:
            images: List of (H, W, 3) images
            projected_points_list: List of ProjectedPoints for each image
            copy_images: Whether to copy images
        
        Returns:
            List of images with overlays
        
        Raises:
            ValueError: If list lengths don't match
        """
        if len(images) != len(projected_points_list):
            raise ValueError(
                f"Number of images ({len(images)}) must match "
                f"projected points ({len(projected_points_list)})"
            )
        
        return [
            self.render(img, proj, copy_image=copy_images)
            for img, proj in zip(images, projected_points_list)
        ]
    
    def _render_points(
        self,
        image: np.ndarray,
        pixels: np.ndarray,
        colors: np.ndarray
    ) -> np.ndarray:
        """
        Render colored points onto image.
        
        Args:
            image: (H, W, 3) output image
            pixels: (N, 2) pixel coordinates
            colors: (N, 3) RGB colors
        
        Returns:
            Modified image
        """
        H, W = image.shape[:2]
        
        # Round pixels to integers
        pixel_coords = np.round(pixels).astype(np.int32)
        
        # Create point mask based on size
        if self.config.point_size == 1:
            # Fast path for single pixel points
            u, v = pixel_coords[:, 0], pixel_coords[:, 1]
            
            # Filter to valid image coordinates
            valid = (u >= 0) & (u < W) & (v >= 0) & (v < H)
            u, v = u[valid], v[valid]
            colors_valid = colors[valid]
            
            # Blend based on mode
            if self.config.blend_mode == 'replace':
                image[v, u] = colors_valid
            elif self.config.blend_mode == 'alpha':
                image[v, u] = self._alpha_blend(
                    image[v, u], colors_valid, self.config.alpha
                )
            elif self.config.blend_mode == 'additive':
                image[v, u] = np.clip(
                    image[v, u].astype(np.int32) + colors_valid.astype(np.int32),
                    0, 255
                ).astype(np.uint8)
        else:
            # Render circles for larger points
            for (u, v), color in zip(pixel_coords, colors):
                self._draw_circle(image, u, v, self.config.point_size, color)
        
        return image
    
    def _draw_circle(
        self,
        image: np.ndarray,
        cx: int,
        cy: int,
        radius: int,
        color: np.ndarray
    ):
        """
        Draw a filled circle on the image.
        
        Args:
            image: Output image
            cx, cy: Circle center
            radius: Circle radius in pixels
            color: RGB color
        """
        H, W = image.shape[:2]
        
        # Create grid of offsets
        y, x = np.ogrid[-radius:radius+1, -radius:radius+1]
        mask = x*x + y*y <= radius*radius
        
        # Calculate bounds
        y_min = max(0, cy - radius)
        y_max = min(H, cy + radius + 1)
        x_min = max(0, cx - radius)
        x_max = min(W, cx + radius + 1)
        
        # Adjust mask for boundary clipping
        mask_y_min = radius - (cy - y_min)
        mask_y_max = mask_y_min + (y_max - y_min)
        mask_x_min = radius - (cx - x_min)
        mask_x_max = mask_x_min + (x_max - x_min)
        
        # Extract valid region
        if mask_y_min < 0 or mask_x_min < 0:
            return  # Circle completely outside
        
        try:
            circle_mask = mask[mask_y_min:mask_y_max, mask_x_min:mask_x_max]
            image_region = image[y_min:y_max, x_min:x_max]
            
            # Blend based on mode
            if self.config.blend_mode == 'replace':
                image_region[circle_mask] = color
            elif self.config.blend_mode == 'alpha':
                image_region[circle_mask] = self._alpha_blend(
                    image_region[circle_mask], color, self.config.alpha
                )
            elif self.config.blend_mode == 'additive':
                image_region[circle_mask] = np.clip(
                    image_region[circle_mask].astype(np.int32) + color.astype(np.int32),
                    0, 255
                ).astype(np.uint8)
        except (IndexError, ValueError):
            # Boundary case, skip
            pass
    
    def _alpha_blend(
        self,
        background: np.ndarray,
        foreground: np.ndarray,
        alpha: float
    ) -> np.ndarray:
        """
        Alpha blend foreground over background.
        
        Args:
            background: Background color(s)
            foreground: Foreground color(s)
            alpha: Foreground opacity
        
        Returns:
            Blended color(s)
        """
        # Handle both single colors and arrays
        bg = background.astype(np.float32)
        fg = foreground.astype(np.float32)
        
        blended = (1 - alpha) * bg + alpha * fg
        
        return blended.astype(np.uint8)
    
    def _add_depth_bar(self, image: np.ndarray) -> np.ndarray:
        """
        Add a depth scale bar to the image.
        
        Args:
            image: Image to add bar to
        
        Returns:
            Image with depth bar
        """
        H, W = image.shape[:2]
        
        # Bar dimensions
        bar_width = 20
        bar_height = min(200, H - 40)
        bar_x = W - bar_width - 10
        bar_y = 20
        
        # Create depth gradient
        depths = np.linspace(
            self.colorizer.depth_min or 0,
            self.colorizer.depth_max or 100,
            bar_height
        )
        colors = self.colorizer.colorize(depths)
        
        # Draw bar
        for i in range(bar_height):
            y = bar_y + i
            image[y:y+1, bar_x:bar_x+bar_width] = colors[bar_height - 1 - i]
        
        # Draw border
        image[bar_y:bar_y+bar_height, bar_x:bar_x+2] = 255  # Left
        image[bar_y:bar_y+bar_height, bar_x+bar_width-2:bar_x+bar_width] = 255  # Right
        image[bar_y:bar_y+2, bar_x:bar_x+bar_width] = 255  # Top
        image[bar_y+bar_height-2:bar_y+bar_height, bar_x:bar_x+bar_width] = 255  # Bottom
        
        return image
    
    def update_config(self, **kwargs):
        """
        Update rendering configuration.
        
        Args:
            **kwargs: Configuration parameters to update
                (point_size, alpha, color_scheme, blend_mode, show_depth_bar)
        
        Example:
            >>> renderer.update_config(point_size=5, alpha=0.9)
        """
        for key, value in kwargs.items():
            if hasattr(self.config, key):
                setattr(self.config, key, value)
            else:
                raise ValueError(f"Invalid config parameter: {key}")
        
        # Update colorizer if color scheme changed
        if 'color_scheme' in kwargs:
            self.colorizer = DepthColorizer(scheme=kwargs['color_scheme'])
    
    def get_overlay_statistics(
        self,
        image: np.ndarray,
        projected_points: ProjectedPoints
    ) -> dict:
        """
        Get statistics about the overlay without rendering.
        
        Args:
            image: Camera image
            projected_points: Projected points
        
        Returns:
            Dictionary with overlay statistics:
                - 'image_size': (width, height)
                - 'valid_points': Number of points to render
                - 'coverage': Fraction of image pixels covered
                - 'depth_range': (min, max) depth values
        """
        H, W = image.shape[:2]
        pixels = projected_points.valid_pixels
        depths = projected_points.valid_depths
        
        # Estimate coverage (approximate for point_size > 1)
        if len(pixels) > 0:
            coverage = len(pixels) / (H * W)
            depth_min, depth_max = depths.min(), depths.max()
        else:
            coverage = 0.0
            depth_min, depth_max = None, None
        
        return {
            'image_size': (W, H),
            'valid_points': len(pixels),
            'coverage': coverage,
            'depth_range': (depth_min, depth_max)
        }
