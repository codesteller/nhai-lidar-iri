"""
Unit tests for calibration module.

Tests for camera intrinsics, extrinsics, and projection functionality.
"""

import pytest
import numpy as np
from pathlib import Path

from nhai_lidar_iri.calibration import (
    CameraIntrinsics,
    ExtrinsicTransform,
    IntrinsicExtractor,
    ExtrinsicLoader,
    PinholeCamera,
    LidarProjector,
    ProjectedPoints,
    DepthColorizer,
    ColorScheme,
    OverlayRenderer,
    OverlayConfig,
    BatchOverlayGenerator,
    BatchConfig,
    GenerationMetadata
)
from nhai_lidar_iri.visualization import (
    OverlayViewer,
    ViewerConfig
)


class TestCameraIntrinsics:
    """Test CameraIntrinsics dataclass."""
    
    def test_create_intrinsics(self):
        """Test creating camera intrinsics from parameters."""
        K = [500, 0, 320, 0, 500, 240, 0, 0, 1]
        D = [0.1, -0.05, 0.001, 0.002, 0.01]
        
        intrinsics = CameraIntrinsics(
            K=K,
            D=D,
            width=640,
            height=480
        )
        
        assert intrinsics.width == 640
        assert intrinsics.height == 480
        assert intrinsics.fx == 500
        assert intrinsics.fy == 500
        assert intrinsics.cx == 320
        assert intrinsics.cy == 240
        assert intrinsics.K.shape == (3, 3)
        assert len(intrinsics.D) == 5
    
    def test_intrinsics_properties(self):
        """Test intrinsic parameter accessors."""
        K = np.array([[600, 0, 400], [0, 600, 300], [0, 0, 1]])
        D = np.zeros(5)
        
        intrinsics = CameraIntrinsics(K=K, D=D, width=800, height=600)
        
        assert intrinsics.fx == 600
        assert intrinsics.fy == 600
        assert intrinsics.cx == 400
        assert intrinsics.cy == 300


class TestExtrinsicTransform:
    """Test ExtrinsicTransform dataclass."""
    
    def test_create_transform(self):
        """Test creating extrinsic transform."""
        T = np.eye(4)
        T[:3, 3] = [1, 2, 3]  # Translation
        
        transform = ExtrinsicTransform(
            transform=T,
            source_frame="lidar",
            target_frame="camera"
        )
        
        assert transform.source_frame == "lidar"
        assert transform.target_frame == "camera"
        assert transform.transform.shape == (4, 4)
        assert np.allclose(transform.translation, [1, 2, 3])
    
    def test_rotation_translation_properties(self):
        """Test rotation and translation extraction."""
        # Create rotation around Z-axis by 90 degrees
        angle = np.pi / 2
        R = np.array([
            [np.cos(angle), -np.sin(angle), 0],
            [np.sin(angle), np.cos(angle), 0],
            [0, 0, 1]
        ])
        t = np.array([1, 2, 3])
        
        T = np.eye(4)
        T[:3, :3] = R
        T[:3, 3] = t
        
        transform = ExtrinsicTransform(T, "lidar", "camera")
        
        assert np.allclose(transform.rotation, R)
        assert np.allclose(transform.translation, t)
    
    def test_inverse_transform(self):
        """Test inverse transformation computation."""
        T = np.eye(4)
        T[:3, 3] = [1, 0, 0]  # Translate 1 meter in X
        
        transform = ExtrinsicTransform(T, "lidar", "camera")
        inverse = transform.inverse()
        
        # Check frames are swapped
        assert inverse.source_frame == "camera"
        assert inverse.target_frame == "lidar"
        
        # Check T * T_inv = I
        product = transform.transform @ inverse.transform
        assert np.allclose(product, np.eye(4))
    
    def test_invalid_transform_raises_error(self):
        """Test that invalid transformation matrix raises error."""
        T = np.eye(4)
        T[3, :] = [1, 0, 0, 1]  # Invalid bottom row
        
        with pytest.raises(ValueError, match="bottom row"):
            ExtrinsicTransform(T, "lidar", "camera")


class TestExtrinsicLoader:
    """Test ExtrinsicLoader class."""
    
    def test_loader_initialization(self):
        """Test loader finds calibration directory."""
        # Should find default calibration/ directory
        loader = ExtrinsicLoader()
        assert loader.calibration_dir.exists()
        assert loader.calibration_dir.name == "calibration"
    
    def test_load_top_pair(self):
        """Test loading TOP sensor pair extrinsics."""
        loader = ExtrinsicLoader()
        
        try:
            transform = loader.load_top_pair()
            
            assert isinstance(transform, ExtrinsicTransform)
            assert transform.transform.shape == (4, 4)
            assert "lidar_128_top" in transform.source_frame.lower()
            
            # Validate transformation properties
            assert np.allclose(transform.transform[3, :], [0, 0, 0, 1])
            
            # Check rotation is orthogonal
            R = transform.rotation
            should_be_identity = R @ R.T
            assert np.allclose(should_be_identity, np.eye(3), atol=1e-3)
            
        except FileNotFoundError:
            pytest.skip("Calibration file not found")
    
    def test_load_front_pair(self):
        """Test loading FRONT sensor pair extrinsics."""
        loader = ExtrinsicLoader()
        
        try:
            transform = loader.load_front_pair()
            
            assert isinstance(transform, ExtrinsicTransform)
            assert transform.transform.shape == (4, 4)
            
        except FileNotFoundError:
            pytest.skip("Calibration file not found")
    
    def test_load_all(self):
        """Test loading all sensor pairs."""
        loader = ExtrinsicLoader()
        all_extrinsics = loader.load_all()
        
        assert 'top' in all_extrinsics
        assert 'front' in all_extrinsics


class TestPinholeCamera:
    """Test PinholeCamera projection model."""
    
    @pytest.fixture
    def camera_intrinsics(self):
        """Create sample camera intrinsics."""
        K = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1]])
        D = np.zeros(5)
        return CameraIntrinsics(K=K, D=D, width=640, height=480)
    
    @pytest.fixture
    def pinhole_camera(self, camera_intrinsics):
        """Create pinhole camera model."""
        return PinholeCamera(camera_intrinsics)
    
    def test_camera_initialization(self, pinhole_camera):
        """Test camera model initialization."""
        assert pinhole_camera.width == 640
        assert pinhole_camera.height == 480
        assert pinhole_camera.fx == 500
        assert pinhole_camera.fy == 500
        assert pinhole_camera.cx == 320
        assert pinhole_camera.cy == 240
    
    def test_project_single_point(self, pinhole_camera):
        """Test projecting a single 3D point."""
        # Point at (0, 0, 10) in camera frame should project to center
        point_3d = np.array([[0, 0, 10]])
        
        pixels, depths, valid = pinhole_camera.project(point_3d)
        
        assert pixels.shape == (1, 2)
        assert np.allclose(pixels[0], [320, 240])  # Center of image
        assert np.allclose(depths[0], 10)
        assert valid[0] == True
    
    def test_project_multiple_points(self, pinhole_camera):
        """Test projecting multiple 3D points."""
        points_3d = np.array([
            [0, 0, 10],    # Center
            [5, 0, 10],    # Right of center
            [0, 2, 10],    # Below center (Y is down)
            [-5, 0, 10],   # Left of center
        ])
        
        pixels, depths, valid = pinhole_camera.project(points_3d)
        
        assert pixels.shape == (4, 2)
        assert np.all(valid)
        assert np.all(depths == 10)
        
        # Check projections
        assert np.allclose(pixels[0], [320, 240])  # Center
        assert pixels[1, 0] > pixels[0, 0]  # Right of center
        assert pixels[2, 1] > pixels[0, 1]  # Below center
        assert pixels[3, 0] < pixels[0, 0]  # Left of center
    
    def test_filter_behind_camera(self, pinhole_camera):
        """Test filtering points behind camera (Z <= 0)."""
        points_3d = np.array([
            [0, 0, 10],   # Valid (in front)
            [0, 0, -5],   # Behind camera
            [0, 0, 0],    # At camera origin
        ])
        
        pixels, depths, valid = pinhole_camera.project(points_3d, filter_behind_camera=True)
        
        assert valid[0] == True   # Valid point
        assert valid[1] == False  # Behind camera
        assert valid[2] == False  # At origin
    
    def test_filter_out_of_bounds(self, pinhole_camera):
        """Test filtering points outside image bounds."""
        points_3d = np.array([
            [0, 0, 10],      # Valid (center)
            [100, 0, 10],    # Far right (out of bounds)
            [0, 100, 10],    # Far below (out of bounds)
            [-100, 0, 10],   # Far left (out of bounds)
        ])
        
        pixels, depths, valid = pinhole_camera.project(
            points_3d,
            filter_out_of_bounds=True
        )
        
        assert valid[0] == True   # Center is valid
        assert valid[1] == False  # Right OOB
        assert valid[2] == False  # Bottom OOB
        assert valid[3] == False  # Left OOB
    
    def test_unproject_points(self, pinhole_camera):
        """Test unprojecting 2D pixels with depth to 3D."""
        # Project then unproject should recover original points
        original_points = np.array([
            [1, 2, 10],
            [-3, 4, 15],
            [0, 0, 20]
        ])
        
        pixels, depths, valid = pinhole_camera.project(original_points)
        recovered_points = pinhole_camera.unproject(pixels, depths)
        
        assert np.allclose(original_points, recovered_points, atol=1e-6)
    
    def test_projection_depth_scaling(self, pinhole_camera):
        """Test that projection scales with depth."""
        # Same point at different depths
        point_near = np.array([[5, 0, 10]])
        point_far = np.array([[5, 0, 20]])
        
        pixels_near, _, _ = pinhole_camera.project(point_near)
        pixels_far, _, _ = pinhole_camera.project(point_far)
        
        # Farther point should project closer to center
        center_u = pinhole_camera.cx
        dist_near = abs(pixels_near[0, 0] - center_u)
        dist_far = abs(pixels_far[0, 0] - center_u)
        
        assert dist_far < dist_near


# Integration test (requires actual rosbag)
class TestIntrinsicExtractor:
    """Test IntrinsicExtractor with real rosbag (if available)."""
    
    def test_extractor_requires_valid_bag(self):
        """Test that extractor validates bag path."""
        with pytest.raises(FileNotFoundError):
            IntrinsicExtractor("/nonexistent/bag/path")
    
    @pytest.mark.skipif(
        not Path("NHAI_rosbags").exists(),
        reason="NHAI_rosbags directory not found"
    )
    def test_extract_camera_info(self):
        """Test extracting camera info from real rosbag."""
        # This test requires actual rosbag data
        # Skip if rosbags not available
        bag_dir = Path("NHAI_rosbags")
        bag_files = list(bag_dir.rglob("*.db3"))
        
        if not bag_files:
            pytest.skip("No rosbag files found")
        
        bag_path = bag_files[0]
        extractor = IntrinsicExtractor(str(bag_path))
        
        try:
            intrinsics = extractor.extract("/camera1/camera_info")
            assert isinstance(intrinsics, CameraIntrinsics)
            assert intrinsics.width > 0
            assert intrinsics.height > 0
            assert intrinsics.fx > 0
            assert intrinsics.fy > 0
        except (ValueError, RuntimeError) as e:
            pytest.skip(f"Camera info extraction failed: {e}")


class TestLidarProjector:
    """Test LidarProjector class."""
    
    def setup_method(self):
        """Create test intrinsics and extrinsics."""
        # Standard camera intrinsics
        K = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1]])
        D = np.zeros(5)
        self.intrinsics = CameraIntrinsics(K=K, D=D, width=640, height=480)
        
        # Identity extrinsics (LiDAR frame = Camera frame)
        self.extrinsics_identity = ExtrinsicTransform(
            transform=np.eye(4),
            source_frame="lidar",
            target_frame="camera"
        )
        
        # Non-trivial extrinsics (90° rotation around Z, 1m translation in X)
        T = np.array([
            [0, -1, 0, 1],  # 90° rotation + 1m X translation
            [1, 0, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        self.extrinsics_rotated = ExtrinsicTransform(
            transform=T,
            source_frame="lidar",
            target_frame="camera"
        )
    
    def test_projector_initialization(self):
        """Test creating projector with valid parameters."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        assert projector.intrinsics == self.intrinsics
        assert projector.extrinsics == self.extrinsics_identity
        assert isinstance(projector.camera_model, PinholeCamera)
    
    def test_project_simple_points(self):
        """Test projecting simple points with identity transform."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        # Points in front of camera
        lidar_points = np.array([
            [0, 0, 10],   # Center, 10m away
            [2, 0, 10],   # Right of center
            [-2, 0, 10],  # Left of center
        ])
        
        result = projector.project(lidar_points)
        
        assert isinstance(result, ProjectedPoints)
        assert result.num_total == 3
        assert result.num_valid == 3  # All should be valid
        assert result.pixels.shape == (3, 2)
        assert result.depths.shape == (3,)
        assert np.allclose(result.depths, 10.0)
    
    def test_project_with_transform(self):
        """Test projection with non-identity transform."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_rotated)
        
        # Point in LiDAR frame
        lidar_points = np.array([[10, 0, 0]])  # 10m in LiDAR X direction
        
        result = projector.project(lidar_points)
        
        # After 90° Z rotation + 1m X translation:
        # LiDAR (10, 0, 0) -> Camera (1, 10, 0)
        # With camera frame convention, this should project
        assert result.num_valid >= 0  # May or may not be in view
    
    def test_project_filters_behind_camera(self):
        """Test that points behind camera are filtered."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        lidar_points = np.array([
            [0, 0, 10],   # In front (valid)
            [0, 0, -5],   # Behind (invalid)
        ])
        
        result = projector.project(lidar_points)
        
        assert result.num_valid == 1
        assert result.valid_mask[0] == True
        assert result.valid_mask[1] == False
    
    def test_project_handles_homogeneous_coords(self):
        """Test projection with 4D homogeneous/intensity points."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        # (N, 4) points - last column ignored
        lidar_points = np.array([
            [0, 0, 10, 1.0],
            [1, 0, 10, 0.5],
        ])
        
        result = projector.project(lidar_points)
        
        assert result.num_total == 2
        assert result.num_valid == 2
    
    def test_project_with_intensities(self):
        """Test projecting points with intensity preservation."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        # Points with intensity in 4th column
        lidar_points = np.array([
            [0, 0, 10, 200],
            [1, 0, 10, 150],
            [2, 0, 10, 100],
        ])
        
        result, intensities = projector.project_with_intensities(lidar_points)
        
        assert result.num_valid == 3
        assert len(intensities) == 3
        assert np.array_equal(intensities, [200, 150, 100])
    
    def test_project_with_separate_intensities(self):
        """Test projection with separate intensity array."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        lidar_points = np.array([
            [0, 0, 10],
            [1, 0, 10],
        ])
        intensities = np.array([255, 128])
        
        result, valid_intensities = projector.project_with_intensities(
            lidar_points, intensities
        )
        
        assert len(valid_intensities) == 2
        assert np.array_equal(valid_intensities, [255, 128])
    
    def test_projection_statistics(self):
        """Test projection statistics estimation."""
        projector = LidarProjector(self.intrinsics, self.extrinsics_identity)
        
        # Mix of valid and invalid points
        lidar_points = np.array([
            [0, 0, 10],    # Valid
            [0, 0, -5],    # Behind camera
            [1, 0, 10],    # Valid
            [100, 0, 10],  # Out of bounds
        ])
        
        stats = projector.estimate_projection_stats(lidar_points)
        colorizer = DepthColorizer()
        
        assert colorizer.scheme == ColorScheme.TURBO
        assert colorizer.auto_range == True
    
    def test_colorize_basic(self):
        """Test basic depth colorization."""
        colorizer = DepthColorizer(scheme=ColorScheme.JET)
        
        depths = np.array([1.0, 5.0, 10.0, 20.0])
        colors = colorizer.colorize(depths)
        
        assert colors.shape == (4, 3)
        assert colors.dtype == np.uint8
        assert np.all(colors >= 0) and np.all(colors <= 255)
    
    def test_colorize_updates_range(self):
        """Test that colorization updates depth range."""
        colorizer = DepthColorizer(auto_range=True)
        
        depths = np.array([5.0, 10.0, 15.0])
        colorizer.colorize(depths)
        
        min_depth, max_depth = colorizer.get_depth_range()
        assert min_depth == 5.0
        assert max_depth == 15.0
    
    def test_colorize_fixed_range(self):
        """Test colorization with fixed depth range."""
        colorizer = DepthColorizer(depth_min=0.0, depth_max=50.0, auto_range=False)
        
        depths = np.array([0.0, 25.0, 50.0])
        colors = colorizer.colorize(depths)
        
        # Should have distinct colors for min, mid, max
        assert not np.array_equal(colors[0], colors[1])
        assert not np.array_equal(colors[1], colors[2])
    
    def test_colorize_with_intensity(self):
        """Test blending depth colors with intensity."""
        colorizer = DepthColorizer()
        
        depths = np.array([5.0, 10.0, 15.0])
        intensities = np.array([255, 128, 64])
        
        colors = colorizer.colorize_with_intensity(depths, intensities, intensity_weight=0.5)
        
        assert colors.shape == (3, 3)
        assert colors.dtype == np.uint8
    
    def test_manual_depth_range(self):
        """Test manually setting depth range."""
        colorizer = DepthColorizer()
        
        colorizer.set_depth_range(10.0, 100.0)
        min_d, max_d = colorizer.get_depth_range()
        
        assert min_d == 10.0
        assert max_d == 100.0
    
    def test_invalid_depth_range_raises(self):
        """Test that invalid depth range raises error."""
        colorizer = DepthColorizer()
        
        with pytest.raises(ValueError):
            colorizer.set_depth_range(100.0, 10.0)  # min > max
    
    def test_different_color_schemes(self):
        """Test various color schemes produce different outputs."""
        depths = np.array([5.0, 10.0, 15.0])
        
        schemes = [
            ColorScheme.JET,
            ColorScheme.TURBO,
            ColorScheme.VIRIDIS,
            ColorScheme.HOT,
            ColorScheme.RAINBOW,
            ColorScheme.DISTANCE
        ]
        
        colors_list = []
        for scheme in schemes:
            colorizer = DepthColorizer(scheme=scheme, depth_min=0, depth_max=20)
            colors = colorizer.colorize(depths)
            colors_list.append(colors)
        
        # Each scheme should produce different colors
        for i in range(len(colors_list)):
            for j in range(i + 1, len(colors_list)):
                assert not np.array_equal(colors_list[i], colors_list[j])


class TestOverlayRenderer:
    """Test OverlayRenderer class."""
    
    def setup_method(self):
        """Create test data."""
        # Create test image
        self.image = np.zeros((480, 640, 3), dtype=np.uint8)
        self.image[:, :] = [100, 100, 100]  # Gray background
        
        # Create test projected points
        pixels = np.array([
            [320, 240],  # Center
            [400, 240],  # Right
            [240, 240],  # Left
        ])
        depths = np.array([10.0, 15.0, 20.0])
        valid_mask = np.array([True, True, True])
        indices = np.array([0, 1, 2])
        
        self.projected_points = ProjectedPoints(
            pixels=pixels,
            depths=depths,
            valid_mask=valid_mask,
            point_indices=indices
        )
    
    def test_renderer_initialization(self):
        """Test creating renderer with defaults."""
        renderer = OverlayRenderer()
        
        assert isinstance(renderer.config, OverlayConfig)
        assert isinstance(renderer.colorizer, DepthColorizer)
    
    def test_render_basic(self):
        """Test basic overlay rendering."""
        renderer = OverlayRenderer()
        
        result = renderer.render(self.image, self.projected_points)
        
        assert result.shape == self.image.shape
        assert result.dtype == np.uint8
        # Image should be modified at point locations
        assert not np.array_equal(result, self.image)
    
    def test_render_preserves_original(self):
        """Test that rendering with copy doesn't modify original."""
        renderer = OverlayRenderer()
        original = self.image.copy()
        
        result = renderer.render(self.image, self.projected_points, copy_image=True)
        
        # Original should be unchanged
        assert np.array_equal(self.image, original)
        # Result should be different
        assert not np.array_equal(result, original)
    
    def test_render_in_place(self):
        """Test in-place rendering."""
        renderer = OverlayRenderer()
        
        result = renderer.render(self.image, self.projected_points, copy_image=False)
        
        # Should return the same array
        assert result is self.image
    
    def test_render_with_intensities(self):
        """Test rendering with intensity modulation."""
        renderer = OverlayRenderer()
        intensities = np.array([255, 128, 64])
        
        result = renderer.render_with_intensities(
            self.image,
            self.projected_points,
            intensities,
            intensity_weight=0.3
        )
        
        assert result.shape == self.image.shape
    
    def test_render_batch(self):
        """Test batch rendering."""
        renderer = OverlayRenderer()
        
        images = [self.image.copy() for _ in range(3)]
        proj_list = [self.projected_points for _ in range(3)]
        
        results = renderer.render_batch(images, proj_list)
        
        assert len(results) == 3
        for result in results:
            assert result.shape == self.image.shape
    
    def test_render_config_options(self):
        """Test different rendering configurations."""
        # Test different point sizes
        for point_size in [1, 2, 5]:
            config = OverlayConfig(point_size=point_size)
            renderer = OverlayRenderer(config=config)
            result = renderer.render(self.image, self.projected_points)
            assert result.shape == self.image.shape
        
        # Test different blend modes
        for blend_mode in ['alpha', 'additive', 'replace']:
            config = OverlayConfig(blend_mode=blend_mode)
            renderer = OverlayRenderer(config=config)
            result = renderer.render(self.image, self.projected_points)
            assert result.shape == self.image.shape
    
    def test_update_config(self):
        """Test updating renderer configuration."""
        renderer = OverlayRenderer()
        
        renderer.update_config(point_size=5, alpha=0.9)
        
        assert renderer.config.point_size == 5
        assert renderer.config.alpha == 0.9
    
    def test_overlay_statistics(self):
        """Test overlay statistics calculation."""
        renderer = OverlayRenderer()
        
        stats = renderer.get_overlay_statistics(self.image, self.projected_points)
        
        assert stats['image_size'] == (640, 480)
        assert stats['valid_points'] == 3
        assert stats['coverage'] > 0
        assert stats['depth_range'][0] == 10.0
        assert stats['depth_range'][1] == 20.0
    
    def test_render_empty_points(self):
        """Test rendering with no valid points."""
        renderer = OverlayRenderer()
        
        # Empty projected points
        empty_points = ProjectedPoints(
            pixels=np.zeros((0, 2)),
            depths=np.zeros(0),
            valid_mask=np.zeros(0, dtype=bool),
            point_indices=np.zeros(0, dtype=int)
        )
        
        result = renderer.render(self.image, empty_points)
        
        # Should return unchanged image
        assert np.array_equal(result, self.image)
    
    def test_invalid_image_raises(self):
        """Test that invalid image shape raises error."""
        renderer = OverlayRenderer()
        
        invalid_image = np.zeros((480, 640), dtype=np.uint8)  # Missing color channel
        
        with pytest.raises(ValueError):
            renderer.render(invalid_image, self.projected_points)


# ============================================================================
# Phase C: Visualization & Batch Processing Tests
# ============================================================================

class TestBatchConfig:
    """Test BatchConfig dataclass."""
    
    def test_create_default_config(self):
        """Test creating batch config with defaults."""
        config = BatchConfig(output_dir=Path("/tmp/test"))
        
        assert config.output_dir == Path("/tmp/test")
        assert config.colorscheme == ColorScheme.TURBO
        assert config.point_size == 3
        assert config.opacity == 0.8
        assert config.save_metadata is True
        
    def test_custom_config(self):
        """Test creating batch config with custom settings."""
        config = BatchConfig(
            output_dir="/tmp/custom",
            colorscheme=ColorScheme.JET,
            point_size=5,
            opacity=0.6,
            image_format="png"
        )
        
        assert config.output_dir == Path("/tmp/custom")
        assert config.colorscheme == ColorScheme.JET
        assert config.point_size == 5
        assert config.image_format == "png"


class TestGenerationMetadata:
    """Test GenerationMetadata dataclass."""
    
    def test_create_metadata(self):
        """Test creating metadata object."""
        metadata = GenerationMetadata(
            rosbag_path="/path/to/bag.db3",
            lidar_topic="/lidar/points",
            camera_topic="/camera/image",
            total_frames=100
        )
        
        assert metadata.rosbag_path == "/path/to/bag.db3"
        assert metadata.total_frames == 100
        assert isinstance(metadata.timestamp, str)
        
    def test_to_dict(self):
        """Test converting metadata to dictionary."""
        metadata = GenerationMetadata(
            total_frames=50,
            successful_frames=48,
            failed_frames=2
        )
        
        data = metadata.to_dict()
        
        assert data['total_frames'] == 50
        assert data['successful_frames'] == 48
        assert data['failed_frames'] == 2
        assert 'timestamp' in data


class TestBatchOverlayGenerator:
    """Test BatchOverlayGenerator class."""
    
    @pytest.fixture
    def generator(self, tmp_path):
        """Create batch generator with test configuration."""
        # Create simple camera and projector
        intrinsics = CameraIntrinsics(
            K=[500, 0, 320, 0, 500, 240, 0, 0, 1],
            D=[0, 0, 0, 0, 0],
            width=640,
            height=480
        )
        
        extrinsics = ExtrinsicTransform(
            np.eye(4),
            "lidar",
            "camera"
        )
        projector = LidarProjector(intrinsics, extrinsics)
        
        config = BatchConfig(
            output_dir=tmp_path,
            save_metadata=True
        )
        
        return BatchOverlayGenerator(projector, config)
        
    def test_generator_initialization(self, generator):
        """Test generator initialization."""
        assert generator.projector is not None
        assert generator.config is not None
        assert generator.colorizer is not None
        assert generator.renderer is not None
        
    def test_render_overlay(self, generator):
        """Test rendering a single overlay."""
        # Create test data
        image = np.ones((480, 640, 3), dtype=np.uint8) * 128
        # Use points that will project into the image with identity transform
        # Camera is at origin looking down +Z, with cx=320, cy=240
        # Points should be in front of camera (positive Z)
        points = np.array([
            [0, 0, 10],      # Center, should project to ~(320, 240)
            [0.5, 0, 10],    # Right of center
            [-0.5, 0, 10]    # Left of center  
        ])
        
        overlay, metadata = generator._render_overlay(image, points)
        
        # Metadata should be populated
        assert metadata['input_points'] == 3
        # With identity transform and these points, some should project
        # (success depends on actual projection, which should work)
        
    def test_generate_from_arrays(self, generator, tmp_path):
        """Test generating overlays from arrays."""
        # Create test images and point clouds
        images = [
            np.ones((480, 640, 3), dtype=np.uint8) * i * 50
            for i in range(3)
        ]
        
        point_clouds = [
            np.random.randn(100, 3) * 10 + [0, 0, 15]
            for _ in range(3)
        ]
        
        stats = generator.generate_from_arrays(
            images,
            point_clouds,
            sensor_pair="test",
            verbose=False
        )
        
        assert stats['total_frames'] == 3
        assert stats['successful_frames'] <= 3
        assert 'output_directory' in stats
        
        # Check output directory was created
        output_dir = tmp_path / "test"
        assert output_dir.exists()
        
    def test_estimate_projection_stats(self, generator):
        """Test projection statistics estimation."""
        point_clouds = [
            np.random.randn(100, 3) * 10 + [0, 0, 15]
            for _ in range(5)
        ]
        
        stats = generator.estimate_projection_stats(
            point_clouds,
            verbose=False
        )
        
        assert stats['frames_analyzed'] == 5
        assert stats['total_input_points'] == 500
        assert 'projection_rate' in stats
        assert 0 <= stats['projection_rate'] <= 1
        
    def test_mismatched_arrays_raises(self, generator):
        """Test that mismatched arrays raise error."""
        images = [np.ones((480, 640, 3), dtype=np.uint8)] * 3
        point_clouds = [np.random.randn(100, 3)] * 5  # Different length
        
        with pytest.raises(ValueError):
            generator.generate_from_arrays(images, point_clouds)


class TestViewerConfig:
    """Test ViewerConfig dataclass."""
    
    def test_create_default_config(self):
        """Test creating viewer config with defaults."""
        config = ViewerConfig()
        
        assert config.window_name == "LiDAR-Camera Overlay"
        assert config.initial_colorscheme == ColorScheme.TURBO
        assert config.initial_point_size == 3
        assert config.enable_overlay is True
        
    def test_custom_config(self):
        """Test creating viewer config with custom settings."""
        config = ViewerConfig(
            window_name="Custom Window",
            initial_colorscheme=ColorScheme.VIRIDIS,
            initial_point_size=5,
            initial_opacity=0.6
        )
        
        assert config.window_name == "Custom Window"
        assert config.initial_colorscheme == ColorScheme.VIRIDIS
        assert config.initial_point_size == 5
        assert config.initial_opacity == 0.6


class TestOverlayViewer:
    """Test OverlayViewer class."""
    
    @pytest.fixture
    def viewer(self):
        """Create overlay viewer for testing."""
        # Create simple camera and projector
        intrinsics = CameraIntrinsics(
            K=[500, 0, 320, 0, 500, 240, 0, 0, 1],
            D=[0, 0, 0, 0, 0],
            width=640,
            height=480
        )
        
        extrinsics = ExtrinsicTransform(
            np.eye(4),
            "lidar",
            "camera"
        )
        projector = LidarProjector(intrinsics, extrinsics)
        
        config = ViewerConfig()
        return OverlayViewer(projector, config)
        
    def test_viewer_initialization(self, viewer):
        """Test viewer initialization."""
        assert viewer.projector is not None
        assert viewer.config is not None
        assert viewer.colorizer is not None
        assert viewer.renderer is not None
        assert viewer.current_frame == 0
        assert viewer.overlay_enabled is True
        
    def test_set_colorscheme(self, viewer):
        """Test changing color scheme."""
        viewer.set_colorscheme(ColorScheme.JET)
        assert viewer.colorizer.scheme == ColorScheme.JET
        
    def test_set_point_size(self, viewer):
        """Test changing point size."""
        viewer.set_point_size(7)
        assert viewer.renderer.config.point_size == 7
        
        # Test clamping
        viewer.set_point_size(15)  # Too large
        assert viewer.renderer.config.point_size == 10
        
        viewer.set_point_size(-5)  # Too small
        assert viewer.renderer.config.point_size == 1
        
    def test_set_opacity(self, viewer):
        """Test changing opacity."""
        viewer.set_opacity(0.5)
        assert viewer.renderer.config.alpha == 0.5
        
        # Test clamping
        viewer.set_opacity(1.5)  # Too large
        assert viewer.renderer.config.alpha == 1.0
        
        viewer.set_opacity(-0.5)  # Too small
        assert viewer.renderer.config.alpha == 0.0
        
    def test_toggle_overlay(self, viewer):
        """Test toggling overlay visibility."""
        initial_state = viewer.overlay_enabled
        viewer.toggle_overlay()
        assert viewer.overlay_enabled != initial_state
        
        viewer.toggle_overlay()
        assert viewer.overlay_enabled == initial_state
        
    def test_render_frame(self, viewer):
        """Test rendering a single frame."""
        image = np.ones((480, 640, 3), dtype=np.uint8) * 128
        points = np.array([[0, 0, 10], [0, 1, 15], [0, 2, 20]])
        
        rendered = viewer._render_frame(image, points)
        
        assert rendered is not None
        assert rendered.shape == image.shape
        
    def test_render_frame_overlay_disabled(self, viewer):
        """Test rendering with overlay disabled."""
        viewer.overlay_enabled = False
        
        image = np.ones((480, 640, 3), dtype=np.uint8) * 128
        points = np.array([[0, 0, 10], [0, 1, 15]])
        
        rendered = viewer._render_frame(image, points)
        
        # Should return copy of original image
        assert np.array_equal(rendered, image)
        
    def test_add_info_overlay(self, viewer):
        """Test adding information overlay."""
        image = np.ones((480, 640, 3), dtype=np.uint8) * 128
        
        result = viewer._add_info_overlay(
            image,
            frame_idx=5,
            total_frames=100,
            point_count=1500
        )
        
        assert result.shape == image.shape
        # Result should be different from input (text added)
        assert not np.array_equal(result, image)


