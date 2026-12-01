#pragma once

#include <vector>
#include <cmath>
#include <omp.h>
#include <cassert>
#include "renderer.hpp"
#include "rng.hpp"

class PathTracer : public AbstractRenderer
{
public:
	Rng mRandomGenerator;

	PathTracer(const Scene& aScene, int aSeed = 1234) : AbstractRenderer(aScene), mRandomGenerator(aSeed) {}

	virtual void RunIteration(int iteration)
	{
		const int resolutionX = int(mScene.mCamera.mResolution.x);
		const int resolutionY = int(mScene.mCamera.mResolution.y);

		for (int pixelID = 0; pixelID < resolutionX * resolutionY; pixelID++)
		{
			const int x = pixelID % resolutionX;
			const int y = pixelID / resolutionX;

			const Vec2f sample = Vec2f(float(x), float(y)) + mRandomGenerator.GetVec2f();

			Ray ray = mScene.mCamera.GenerateRay(sample);

			auto intersection = mScene.FindClosestIntersection(ray);

			if (!intersection) {
				if (const BackgroundLight* background = mScene.GetBackground()) {
					mFramebuffer.AddColor(sample, background->Evaluate(ray.direction));
				}
				continue;
			}

			if (intersection->lightID >= 0) {
				auto light = mScene.GetLightPtr(intersection->lightID);
				mFramebuffer.AddColor(sample, light->Evaluate(ray.direction));
				continue;
			}

			CoordinateFrame frame;
			frame.SetFromZ(intersection->normal);
		
			const Vec3f surfacePointer = ray.origin + ray.direction * intersection->distance;
			const Vec3f incomingDir = frame.ToLocal(-ray.direction);
			
			auto material = mScene.GetMaterial(intersection->materialID);

			const Vec3f LoBRDF = SampleBRDF(surfacePointer, incomingDir, material, frame);
			const Vec3f LoLight = SampleLight(surfacePointer, incomingDir, material, frame);

			mFramebuffer.AddColor(sample, LoBRDF + LoLight);
		}
		mIterations++;
	}

private:
	float EvaluateLightPdf(const AbstractLight* light, const Vec3f& surfacePoint, const Vec3f& lightPoint) const {
		const int n = mScene.GetLightCount();

		if (n == 0 || !light || dynamic_cast<const PointLight*>(light)) {
			return 0.f;
		}

		float pdf = light->PDF(surfacePoint, lightPoint);

		if (const auto* area = dynamic_cast<const AreaLight*>(light)) {
			const Vec3f toLightPoint = lightPoint - surfacePoint;
			const float distance = toLightPoint.Length();

			if (distance <= 0.f) {
				return 0.f;
			}

			const float cosLight = Dot(area->mFrame.mZ, -toLightPoint / distance);

			if (cosLight <= 0.f) {
				return 0.f;
			}

			pdf = PdfAtoW(pdf, distance, cosLight);
		}

		return pdf / n;
	}

	Vec3f SampleBRDF(const Vec3f& surfacePoint, const Vec3f& incomingDir, const Material& material, const CoordinateFrame& frame) {
		auto [localDir, brdf, pdfBRDF] = material.SampleReflectedDirection(incomingDir, mRandomGenerator);

		if (pdfBRDF <= 0.f || localDir.z <= 0.f) {
			return {0.f};
		}

		const Vec3f worldDir = frame.ToWorld(localDir);

		Ray reflectedRay(surfacePoint, worldDir, EPSILON_RAY);

		auto reflectedIntersection = mScene.FindClosestIntersection(reflectedRay);

		Vec3f Li(0.f);
		float pdfLight = 0.f;

		if (reflectedIntersection) {
			if (reflectedIntersection->lightID >= 0) {
				const AbstractLight* light = mScene.GetLightPtr(reflectedIntersection->lightID);
				Li = light->Evaluate(worldDir);

				const Vec3f lightPoint = surfacePoint + worldDir * reflectedIntersection->distance;
				pdfLight = EvaluateLightPdf(light, surfacePoint, lightPoint);
			}
		}
		else {
			if (const BackgroundLight* background = mScene.GetBackground()) {
				Li = background->Evaluate(worldDir);

				pdfLight = EvaluateLightPdf(background, surfacePoint, surfacePoint + worldDir);
			}
		}

		const float cosTheta = localDir.z;
		const Vec3f Lo = Li * brdf * cosTheta / (pdfBRDF + pdfLight);

		return Lo;
	}


	Vec3f SampleLight(const Vec3f& surfacePoint, const Vec3f& incomingDir, const Material& material, const CoordinateFrame& frame) {
		const int lightCount = mScene.GetLightCount();

		if (lightCount == 0) {
			return { 0.f };
		}

		int randomLightID = std::floor(mRandomGenerator.GetUniformRand() * lightCount);

		auto light = mScene.GetLightPtr(randomLightID);

		auto [lightPoint, intensity, pdfNative] = light->SamplePointOnLight(surfacePoint, mRandomGenerator);

		if (pdfNative <= 0.f || intensity.Max() <= 0.f) {
			return { 0.f };
		}

		pdfNative /= lightCount;

		const Vec3f toLight = lightPoint - surfacePoint;
		const float lightDistance = toLight.Length();

		if (lightDistance <= 0.f) {
			return { 0.f };
		}

		const Vec3f worldLightDir = toLight / lightDistance;
		const Vec3f localLightDir = frame.ToLocal(worldLightDir);

		const float cosTheta = localLightDir.z;

		if (cosTheta <= 0.f) {
			return { 0.f };
		}

		Ray shadowRay(surfacePoint, worldLightDir, EPSILON_RAY);

		if (mScene.FindAnyIntersection(shadowRay, lightDistance)) {
			return { 0.f };
		}

		const Vec3f brdf = material.EvaluateBRDF(incomingDir, localLightDir);

		float weight = 1.f;

		if (!dynamic_cast<const PointLight*>(light)) {
			const float pdfLight = EvaluateLightPdf(light, surfacePoint, lightPoint);

			if (pdfLight <= 0.f) {
				return { 0.f };
			}

			const float pdfBRDF = material.PDF(incomingDir, localLightDir);
			weight = pdfLight / (pdfLight + pdfBRDF);
		}

		return intensity * brdf * cosTheta * weight / pdfNative;
	}

};
